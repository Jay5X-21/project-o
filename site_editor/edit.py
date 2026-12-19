#!/usr/bin/env python3
"""Edit the project website in the browser and save straight into docs/index.html.

    python3 site_editor/edit.py

opens http://localhost:8106/edit, which is the real page with its text, links, photos and
video list editable. http://localhost:8106/ is the plain site. Only this computer can reach
the server, and nothing here is part of the published site (that is docs/ alone).

Saving rewrites only the blocks that were edited; the rest of index.html stays byte for byte
the same. If the file changed on disk in the meantime, the two sets of changes are merged.

Comments for Claude are kept in site_editor/comments.json (not committed). Each has the note
(text), where it points (where, near = closest id, tag, quote, context = start of the element's
text) and a status: open (not sent), sent, working, done. For Claude:

    python3 site_editor/edit.py --wait                wait for sent comments, print them, mark them working
    python3 site_editor/edit.py --done 3 "Shortened"  finish comment 3 and show a short answer on the page
    python3 site_editor/edit.py --ask 3 "Which one?"  hand comment 3 back with a question; it can be sent again
"""
import argparse
import hashlib
import html
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import webbrowser
from contextlib import contextmanager
from functools import partial
from html.parser import HTMLParser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

try:
    import fcntl
except ImportError:  # Windows
    fcntl = None

HERE = Path(__file__).resolve().parent
VOID = {'area', 'base', 'br', 'col', 'embed', 'hr', 'img', 'input', 'link', 'meta', 'source', 'track', 'wbr'}
IMAGE_TYPES = {'.webp', '.png', '.jpg', '.jpeg', '.gif', '.svg', '.avif'}
MAX_BODY = 64 * 1024 * 1024

# what the editor may add to the page, and the attributes it may set on those tags
NEW_TAGS = {'p': (), 'li': (), 'ul': (), 'ol': (), 'br': (), 'strong': (), 'em': (), 'code': (), 'sub': (), 'sup': (),
            'a': ('href',), 'img': ('src', 'alt', 'width', 'height')}
RENAME = {'b': 'strong', 'i': 'em'}


class BadEdit(Exception):
    pass


class Conflict(Exception):
    pass


class Outline(HTMLParser):
    """Source positions of every element, numbered in document order."""

    def __init__(self, source):
        super().__init__(convert_charrefs=True)
        self.source = source
        self.lines = [0] + [m.end() for m in re.finditer('\n', source)]
        self.items, self.open, self.errors = [], [], []
        self.feed(source)
        self.close()
        self.errors += [f'<{self.items[n]["tag"]}> is never closed' for n in self.open]

    def here(self):
        line, col = self.getpos()
        return self.lines[line - 1] + col

    def add(self, tag):
        start = self.here()
        stop = start + len(self.get_starttag_text())
        in_svg = any(self.items[n]['tag'] == 'svg' for n in self.open)
        self.items.append({'tag': tag, 'start': start, 'inner': stop, 'inner_end': stop, 'end': stop, 'in_svg': in_svg})

    def handle_starttag(self, tag, attrs):
        self.add(tag)
        if tag not in VOID:
            self.open.append(len(self.items) - 1)

    def handle_startendtag(self, tag, attrs):
        self.add(tag)

    def handle_endtag(self, tag):
        if not self.open or self.items[self.open[-1]]['tag'] != tag:
            self.errors.append(f'unexpected </{tag}> on line {self.getpos()[0]}')
            return
        item = self.items[self.open.pop()]
        item['inner_end'] = self.here()
        item['end'] = self.source.index('>', item['inner_end']) + 1


def escape_text(text):
    return (html.escape(text, quote=False).replace('\u00a0', '&nbsp;').replace('\u2011', '&#8209;'))


def escape_attr(text):
    return str(text).replace('&', '&amp;').replace('"', '&quot;').replace('<', '&lt;').replace('\u00a0', '&nbsp;')


ATTR = re.compile(r'''\s+([^\s=>/"']+)(?:\s*=\s*("[^"]*"|'[^']*'|[^\s>"']+))?''')


def with_attrs(tag_source, changes):
    """The start tag with some attributes set (value) or removed (None); the rest is untouched."""
    left = dict(changes)
    head = re.match(r'<[^\s/>]+', tag_source).group()

    def swap(m):
        name = m.group(1).lower()
        if name not in changes:
            return m.group()
        value = left.pop(name, None)
        return '' if value is None else f' {m.group(1)}="{escape_attr(value)}"'

    body, tail = re.fullmatch(r'(.*?)(\s*/?>)', tag_source[len(head):], re.S).groups()
    body = ATTR.sub(swap, body)
    body += ''.join(f' {n}="{escape_attr(v)}"' for n, v in left.items() if v is not None)
    return head + body + tail


def apply_edits(source, edits):
    """Return source with each edited element rewritten; see ser() in editor.js for the node format."""
    outline = Outline(source)
    if outline.errors:
        raise BadEdit('index.html has broken tags: ' + '; '.join(outline.errors[:3]))

    def element(n):
        if not isinstance(n, int) or not 0 <= n < len(outline.items):
            raise BadEdit(f'unknown element {n}')
        return outline.items[n]

    def render(node):
        if isinstance(node, str):
            return escape_text(node)
        if 'c' in node:
            return '<!--' + node['c'].replace('-->', '') + '-->'
        if 'r' in node:
            el = element(node['r'])
            start = source[el['start']:el['inner']]
            if node.get('a'):
                start = with_attrs(start, node['a'])
            if 'json' in node:
                inner = json.dumps(node['json'], ensure_ascii=False).replace('</', '<\\/')
            elif 'k' in node:
                inner = ''.join(map(render, node['k']))
            else:
                inner = source[el['inner']:el['inner_end']]
            return start + inner + source[el['inner_end']:el['end']]
        kids = ''.join(map(render, node.get('k', [])))
        tag = RENAME.get(node['t'], node['t'])
        if tag not in NEW_TAGS:  # leftovers of rich-text editing, such as <span style>: keep the words only
            return kids
        attrs = ''.join(f' {a}="{escape_attr(node["a"][a])}"' for a in NEW_TAGS[tag] if node.get('a', {}).get(a) is not None)
        return f'<{tag}{attrs}>' + ('' if tag in VOID else f'{kids}</{tag}>')

    out, at = [], 0
    for edit in sorted(edits, key=lambda e: element(e['r'])['start']):
        el = element(edit['r'])
        if el['start'] < at:
            raise BadEdit('overlapping edits')
        out += [source[at:el['start']], render(edit)]
        at = el['end']
    result = ''.join(out) + source[at:]
    errors = Outline(result).errors
    if errors:
        raise BadEdit('the result would have broken tags: ' + '; '.join(errors[:3]))
    return result


def merge(disk, prev, mine, keep_mine):
    """Three-way merge of what is on disk with what the editor made, both starting from prev."""
    with tempfile.TemporaryDirectory() as tmp:
        files = []
        for name, text in (('disk', disk), ('prev', prev), ('mine', mine)):
            files.append(os.path.join(tmp, name))
            with open(files[-1], 'w', encoding='utf-8', newline='') as f:
                f.write(text)
        cmd = ['git', 'merge-file', '-p'] + (['--theirs'] if keep_mine else []) + files
        try:
            done = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        except OSError:
            raise Conflict()
    if done.returncode:
        raise Conflict()
    return done.stdout.decode('utf-8')


def digest(text):
    return hashlib.sha256(text.encode('utf-8')).hexdigest()


class Comments:
    """Notes left on the page. The server and the --wait and --done commands share one file."""
    FIELDS = ('text', 'where', 'near', 'tag', 'quote', 'context')

    def __init__(self, path):
        self.path = Path(path)

    def list(self):
        try:
            return json.loads(self.path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return []

    @contextmanager
    def change(self):
        with open(f'{self.path}.lock', 'w') as lock:
            if fcntl:
                fcntl.flock(lock, fcntl.LOCK_EX)
            notes = self.list()
            yield notes
            tmp = Path(f'{self.path}.saving')
            tmp.write_text(json.dumps(notes, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
            os.replace(tmp, self.path)

    def handle(self, request):
        op = request['op']
        with self.change() as notes:
            if op == 'add':
                note = {k: str(request['comment'].get(k) or '') for k in self.FIELDS}
                if not note['text'].strip():
                    raise BadEdit('the comment is empty')
                notes.append({'id': max([n['id'] for n in notes], default=0) + 1, 'status': 'open', **note})
            elif op == 'delete':
                notes[:] = [n for n in notes if n['id'] not in request['ids']]
            elif op == 'send':
                for n in notes:
                    if n['status'] == 'open':
                        fresh = request['anchors'].get(str(n['id']), {})
                        n.update({k: str(v) for k, v in fresh.items() if k in self.FIELDS}, status='sent')
            else:
                raise BadEdit(f'unknown request {op}')
            return list(notes)

    def wait(self):
        while not any(n['status'] == 'sent' for n in self.list()):
            time.sleep(1)
        with self.change() as notes:
            picked = [n for n in notes if n['status'] == 'sent']
            for n in picked:
                n['status'] = 'working'
        return picked

    def reply(self, number, status, answer):
        with self.change() as notes:
            found = [n for n in notes if n['id'] == number]
            for n in found:
                n.update(status=status, answer=answer)
        return bool(found)


class Server(ThreadingHTTPServer):
    request_queue_size = 128  # the page asks for dozens of images at once; the default of 5 drops some

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], ConnectionError):  # browsers drop video requests all the time
            super().handle_error(request, client_address)


class Site:
    def __init__(self, folder):
        self.folder = Path(folder).resolve()
        self.index = self.folder / 'index.html'

    def read(self):
        with open(self.index, encoding='utf-8', newline='') as f:
            return f.read()

    def write(self, text):
        tmp = self.index.with_name('.index.html.saving')
        try:
            with open(tmp, 'w', encoding='utf-8', newline='') as f:
                f.write(text)
            shutil.copymode(self.index, tmp)
            os.replace(tmp, self.index)
        finally:
            if tmp.exists():
                tmp.unlink()

    def edit_page(self):
        """index.html with every element numbered and the editor added."""
        source = self.read()
        outline = Outline(source)
        if outline.errors:
            raise BadEdit('index.html has broken tags: ' + '; '.join(outline.errors[:3]))
        out, at = [], 0
        for n, el in enumerate(outline.items):
            if el['in_svg']:
                continue
            cut = el['start'] + 1 + len(el['tag'])
            out += [source[at:cut], f' data-e="{n}"']
            at = cut
        page = ''.join(out) + source[at:]
        base = json.dumps(source).replace('<', '\\u003c')
        extra = (f'<script type="application/json" id="ed-base">{base}</script>\n'
                 '<script src="/__edit/editor.js"></script>\n')
        head, body_end, tail = page.rpartition('</body>')
        return head + extra + body_end + tail

    def save(self, request):
        prev = request['prev']
        mine = apply_edits(request['base'], request['edits'])
        disk = self.read()
        text = mine if disk == prev else merge(disk, prev, mine, request.get('force', False))
        if text != disk:
            self.write(text)
        return {'mine': mine, 'hash': digest(text), 'merged': text != mine}

    def add_image(self, name, data):
        stem, ext = os.path.splitext(os.path.basename(name).lower())
        if ext not in IMAGE_TYPES:
            raise BadEdit(f'{ext or "this file"} is not an image type the site can show')
        stem = re.sub(r'[^a-z0-9]+', '-', stem).strip('-') or 'photo'
        folder = self.folder / 'img'
        folder.mkdir(exist_ok=True)
        n = 1
        while True:
            path = folder / (f'{stem}{"" if n == 1 else f"-{n}"}{ext}')
            try:
                with open(path, 'xb') as f:
                    f.write(data)
                return {'path': f'img/{path.name}'}
            except FileExistsError:
                if path.read_bytes() == data:
                    return {'path': f'img/{path.name}'}
                n += 1


class Handler(SimpleHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def __init__(self, *args, site, comments, **kwargs):
        self.site, self.comments = site, comments
        super().__init__(*args, directory=str(site.folder), **kwargs)

    def log_message(self, *args):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def reply(self, body, status=200, kind='application/json'):
        data = (body if isinstance(body, str) else json.dumps(body)).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', f'{kind}; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def local(self):
        """Refuse requests that other websites could send through the browser."""
        port = self.server.server_address[1]
        hosts = {f'localhost:{port}', f'127.0.0.1:{port}'}
        origin = self.headers.get('Origin')
        if self.headers.get('Host') in hosts and (origin is None or urlsplit(origin).netloc in hosts):
            return True
        self.close_connection = True
        self.reply({'error': 'This server only answers pages on this computer.'}, 403)
        return False

    def do_GET(self):
        if not self.local():
            return
        path = urlsplit(self.path).path
        try:
            if path in ('/edit', '/edit/'):
                self.reply(self.site.edit_page(), kind='text/html')
            elif path == '/__edit/editor.js':
                self.reply((HERE / 'editor.js').read_text(encoding='utf-8'), kind='text/javascript')
            elif path == '/__edit/state':
                self.reply({'hash': digest(self.site.read()), 'comments': self.comments.list()})
            elif self.headers.get('Range'):
                self.send_part()
            else:
                super().do_GET()
        except (FileNotFoundError, BadEdit) as e:
            self.reply(f'Cannot open the page: {e}\n', 404 if isinstance(e, FileNotFoundError) else 500, 'text/plain')
        except (BrokenPipeError, ConnectionResetError):
            self.close_connection = True

    def send_part(self):
        """Byte ranges, which browsers need to play and seek videos."""
        path = self.translate_path(self.path)
        m = re.fullmatch(r'bytes=(\d*)-(\d*)', self.headers['Range'].strip())
        if not os.path.isfile(path) or not m or not any(m.groups()):
            return super().do_GET()
        size = os.path.getsize(path)
        first, last = m.groups()
        start = int(first) if first else max(0, size - int(last))
        stop = min(int(last), size - 1) if first and last else size - 1
        if start > stop:
            self.send_response(416)
            self.send_header('Content-Range', f'bytes */{size}')
            self.send_header('Content-Length', '0')
            return self.end_headers()
        self.send_response(206)
        self.send_header('Content-Type', self.guess_type(path))
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Content-Range', f'bytes {start}-{stop}/{size}')
        self.send_header('Content-Length', str(stop - start + 1))
        self.end_headers()
        with open(path, 'rb') as f:
            f.seek(start)
            left = stop - start + 1
            while left:
                chunk = f.read(min(left, 1 << 18))
                if not chunk:
                    break
                self.wfile.write(chunk)
                left -= len(chunk)

    def do_POST(self):
        if not self.local():
            return
        size = int(self.headers.get('Content-Length') or 0)
        # the custom header makes browsers block this request when another site sends it
        if self.headers.get('X-Site-Editor') != '1' or size > MAX_BODY:
            self.close_connection = True
            return self.reply({'error': 'Request refused.'}, 403)
        body = self.rfile.read(size)
        url = urlsplit(self.path)
        try:
            if url.path == '/__edit/save':
                result = self.site.save(json.loads(body))
                print(f'saved {self.site.index}' + (' (merged with changes made on disk)' if result['merged'] else ''))
                self.reply(result)
            elif url.path == '/__edit/comments':
                self.reply(self.comments.handle(json.loads(body)))
            elif url.path == '/__edit/image':
                self.reply(self.site.add_image(parse_qs(url.query).get('name', [''])[0], body))
            else:
                self.reply({'error': 'Not found.'}, 404)
        except Conflict:
            self.reply({'error': 'conflict'}, 409)
        except (BadEdit, KeyError, TypeError, ValueError, OSError) as e:
            self.reply({'error': f'Nothing was saved: {e}'}, 500)


def main():
    ap = argparse.ArgumentParser(description='Edit the project website in the browser.')
    ap.add_argument('--site', default=HERE.parent / 'docs', help='folder that holds index.html (default: docs)')
    ap.add_argument('--port', type=int, default=8106)
    ap.add_argument('--no-open', action='store_true', help='do not open the browser')
    ap.add_argument('--comments', default=HERE / 'comments.json', help='where comments for Claude are kept')
    ap.add_argument('--wait', action='store_true', help='wait for comments sent from the page, print them and exit')
    ap.add_argument('--done', nargs=2, metavar=('ID', 'ANSWER'), help='mark a comment as done')
    ap.add_argument('--ask', nargs=2, metavar=('ID', 'QUESTION'), help='hand a comment back with a question')
    args = ap.parse_args()
    comments = Comments(args.comments)
    if args.wait:
        return print(json.dumps(comments.wait(), ensure_ascii=False, indent=2))
    for status, reply in (('done', args.done), ('open', args.ask)):
        if reply:
            return None if comments.reply(int(reply[0]), status, reply[1]) else ap.error(f'no comment {reply[0]}')
    site = Site(args.site)
    if not site.index.is_file():
        ap.error(f'{site.index} does not exist. Is the branch with the website checked out?')
    url = f'http://localhost:{args.port}/edit'
    try:
        server = Server(('127.0.0.1', args.port), partial(Handler, site=site, comments=comments))
    except OSError:
        ap.error(f'port {args.port} is in use. The editor may already be running at {url}; if not, add --port 8107.')
    print(f'Editing {site.index}\n  editor  {url}\n  site    http://localhost:{args.port}/\nPress Ctrl+C to stop.', flush=True)
    if not args.no_open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()


if __name__ == '__main__':
    main()
