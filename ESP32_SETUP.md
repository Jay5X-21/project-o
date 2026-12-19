How to compile and flash esp32:

Building:
- Install docker desktop

```bash
docker compose -f child/firmware/docker-compose.yml build
docker compose -f child/firmware/docker-compose.yml run --rm child idf.py build
```

Flashing (for mac):
```bash
docker compose -f child/firmware/docker-compose.yml run --rm child idf.py -p {your port} flash
```
ex: docker compose -f child/firmware/docker-compose.yml run --rm child idf.py -p /dev/cu.usbmodem101 flash

One command:
```bash
cd ~/!!path!!/opossum_drone/child/firmware/build

python3 -m esptool --chip esp32c6 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-size 2MB --flash-freq 80m 0x0 build/bootloader/bootloader.bin 0x8000 build/partition_table/partition-table.bin 0x10000 build/opossum_child.bin

python3 -m esptool --chip esp32s3 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-size 8MB --flash-freq 80m 0x0 build/bootloader/bootloader.bin 0x8000 build/partition_table/partition-table.bin 0x10000 build/opossum_camera.bin

```
