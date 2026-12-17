🐉 Max Dragon Den: Updated Files

I've packaged the updated Python server and website, including the MAXDIAG handling improvements.

📦
Download Max Dragon Den Complete Package.zip
Included files
server.py: Optimized USB receiver and API
index.html: Horizontal live display and remote controls
requirements.txt: Python dependencies
README.txt: Installation instructions
✅ Improvements
Separates MAXDIAG messages from MAX1 image packets
Rejects incomplete or malformed frames
Displays USB diagnostics in the browser
Supports diagnostics on/off buttons (D and d)
Preserves all existing pet commands
Keeps the horizontal 240 × 172 display
Shows FPS, USB throughput and decoding time
🚀 Installation

Stop your old server with Ctrl+C.

Extract the ZIP into a new folder, open PowerShell there, and run:

- python -m pip install -r requirements.txt
- $env:MAX_SERIAL_PORT="COM24"
- python server.py
 

Open Max's Live Screen.

Your coworker can use http://10.0.1.172:8765/ if your IP is unchanged.

⚠️ Important: ESP32 firmware

This ZIP contains the complete updated Python server, not the ESP32 firmware.

The firmware AI still needs to implement and flash the packet-transmission fix that prevents the 200 ms deadline from interrupting frames.

The Python files have been syntax-checked, but the complete setup has not yet been tested with your ESP32.

Once the firmware is updated, run the server and click Enable Diagnostics. You can then see the MAXDIAG reports directly on the website.
