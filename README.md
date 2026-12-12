# Tennis swing logger

I wanted to see how much vibration travels from my racket to my arm and whether adding a gel pad to a forearm band makes a difference.

## Recording a swing

I use two ESP32-C6 boards. The [racket board](firmware/Simple_Racket/Simple_Racket.ino) sends a trigger over ESP-NOW when the gyro reaches 500°/s. The [arm board](firmware/Arm_Compact/Arm_Compact.ino) records my wrist and forearm and shows the results on an OLED. Both boards save half a second before the trigger and one second after it.

I use the Arduino IDE with ESP32 board support and the Adafruit GFX and SSD1306 libraries. The ADXL375 sensors use SPI on pins 6 (SCK), 2 (MISO) and 7 (MOSI). Chip select is 18 for the racket and wrist on their respective boards and 19 for the forearm. The gyro and OLED use pins 8 and 9 for I²C.

## Analyzing the data

Replace COM4 and COM5 with your board ports. Use a new folder for each session.

```sh
python -m pip install -r requirements.txt
python analysis/download_swings.py --port COM4 --output data/day1/racket
python analysis/download_swings.py --port COM5 --output data/day1/arm
python analysis/analyze_vibration.py --session data/day1
```

I check the timing and sensor flags in `results/per_swing.csv` first. The gyro can trigger before I hit the ball, so the script looks for a sudden change in racket acceleration. It uses a 20–200 Hz Butterworth filter for overall RMS and a Hann window and FFT for individual frequency bands.

To compare no band, band only and band with gel, run `python analysis/compare_bands.py data/day1`. Fill in `trials.csv` and run it again. This comparison uses the racket peak and the next 200 ms. It selects full swings with a first-second mean of 6.3–6.8 g.
