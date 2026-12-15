# Multichannel juice photometer

Source files for sections 4 and 7 of *A Low-Cost Multichannel Photometer for Fruit Juice Analysis*. Download the release ZIP, extract it to a writable folder and keep each sketch inside its matching folder.

## Hardware and setup

Arduino Nano 33 BLE Sense Rev2, Pimoroni AS7343 (I²C address 0x39), and a heatsink-mounted white LED driven by an LDD-350LW. These sketches assume the inverting D9 / 2N3904 DIM circuit in Figure 3. Keep 12 V disconnected while uploading. Cover the LED before applying 12 V.

In Arduino IDE install Arduino Mbed OS Nano Boards, Adafruit AS7343 and Adafruit BusIO. Select the board and note its port. Upload one sketch at a time. For the checks use Serial Monitor at 115200 baud with Newline.

1. Upload [Wiring_Check](Wiring_Check/Wiring_Check.ino). Confirm a reply at 0x39. Send `0`, connect 12 V and send `b` for three flashes. Disconnect 12 V.
2. Upload [Sensor_Check](Sensor_Check/Sensor_Check.ino). Check sensor initialisation. Send `b0`, reconnect 12 V and send `s` for the brightness test. Send `b0` and disconnect 12 V.
3. Upload [Arduino_Reading_Script](Arduino_Reading_Script/Arduino_Reading_Script.ino). Close Serial Monitor and Serial Plotter before opening the notebook.

## Measurement

Open [the acquisition notebook](Data_Collect_Calculation_Average_Sweep_T_A_Reported.ipynb) locally in JupyterLab or VS Code with a Python 3 kernel. The browser preview on GitHub cannot access the Arduino. Run the first cell to install pyserial and openpyxl. Set COM_PORT in cell 2, check the output folder and run the remaining cells in order. Run main() once.

Close the lids, connect 12 V and enter each command separately at the notebook prompt. For a water reference, enter `Brightness 50`, `Repeats 5`, `Name Water blank`, then `Blank`. Wait for confirmation. Insert the sample, close the lid and enter `Name Apple 10% P1`, then `Sample`. Wait for the workbook update. End with `Quit` and wait for the final save before disconnecting 12 V and USB.

Keep the workbook closed while measuring. Each session saves an Excel workbook and text log beside the notebook. Reblank after resetting or changing the optics. See section 7 for repeat measurements and quality checks.

## Scope

This package contains acquisition software. It excludes CAD, trained models, data and third-party libraries. Dependencies retain their own licences.
