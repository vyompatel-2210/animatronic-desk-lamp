# Animatronic Desk Lamp

I designed and programmed a sound-reactive cardboard desk lamp with four servo-driven joints and expressive OLED eyes. Three Arduino boards communicate over I²C to coordinate motion, eye animations, and sound. I built a browser dashboard to adjust each joint, trigger gestures, and view the live ESP32 camera feed.

![Full cardboard lamp with smiling OLED eyes alongside a close-up of its open-eye expression](docs/lamp-demo.png)

*AI-edited presentation of two prototype photos. The full view shows the articulated arm and electronics base. The close-up shows the camera, ultrasonic sensor, and OLED face.*

## Firmware

| Sketch | Board | Role |
| --- | --- | --- |
| NodeA_Noise | UNO R3 | Coordinates the I²C bus, draws the OLED eyes, and accepts USB commands |
| NodeB_Motion | UNO R3 | Drives pan, shoulder, elbow, and wrist |
| NodeC_VoiceFix | UNO R4 WiFi | Reads the microphone on A1 and plays audio through the DAC on A0 |
| Camera_LowMemory | ESP32-CAM | Serves an MJPEG stream over Wi-Fi |

## Run the control panel

1. Open each sketch in Arduino IDE and select its corresponding board. Install the Adafruit SSD1306, Adafruit GFX, and Servo libraries. Check the servo signal pins against Node B before powering the arm. The archived sketch uses D4 for the shoulder. For a build wired to D10, set PIN_SHOULDER to 10 before upload.
2. Connect the Arduino nodes over SDA, SCL, and common ground. The prototype uses a separate battery supply for the servos. Upload each sketch to its own board.
3. Enter local Wi-Fi settings in a local copy of the camera sketch. Upload it, open its serial monitor at 115200 baud, and copy the stream URL.
4. On Windows, run `py -m pip install pyserial`. Close the serial monitor for Node A, then run `py tracker_bridge.py --port COM5 --control 8000` from the repository directory. Substitute the actual Node A port.
5. Open http://localhost:8000. Move one slider at a time to check the joints. Paste the camera stream URL and select **Start camera**.

The public audio demo uses a synthesized cue. The camera worked intermittently on the physical prototype, and cardboard around the ultrasonic sensor made distance readings unreliable. The dashboard supports manual control independently of the camera.
