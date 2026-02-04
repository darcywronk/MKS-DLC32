#!bash
ls -la  ~/.platformio/packages/tool-esptoolpy/test/secure_images/bootloader.bin \
ls -la  ~/mallet/MKS-DLC32-FIRMWARE/Firmware/.pio/build/mks_dlc32_v2_1/partitions.bin \
ls -la  ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin \
ls -la  ~/mallet/MKS-DLC32-FIRMWARE/Firmware/.pio/build/mks_dlc32_v2_1/firmware.bin

python3 -m esptool --chip esp32 --port /dev/cu.usbserial-210 --baud 460800 erase-flash

python3 -m esptool --chip esp32 --port /dev/cu.usbserial-210 --baud 460800 \
  write-flash --flash-mode dio --flash-size detect \
  0x1000  ~/.platformio/packages/tool-esptoolpy/test/secure_images/bootloader.bin \
  0x8000  ~/mallet/MKS-DLC32-FIRMWARE/Firmware/.pio/build/mks_dlc32_v2_1/partitions.bin \
  0xe000  ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin \
  0x10000 ~/mallet/MKS-DLC32-FIRMWARE/Firmware/.pio/build/mks_dlc32_v2_1/firmware.bin

