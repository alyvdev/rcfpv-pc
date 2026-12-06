# RC FPV Drone PC Controller

Fly cheap Wi-Fi camera drones (E88 / E99 / E58 class, "RC FPV" and "RC UFO" apps) from a Windows, macOS or Linux computer with the keyboard. Live camera view and a camera-based altitude assist are included.

Python standard library only. No `pip install`, no ffmpeg.

## Quick start

1. Power on the drone and join its Wi-Fi network from your computer (the name looks like `WiFi_...`, `WIFI_8K_...` or `E88...`). Disconnect Ethernet and other Wi-Fi networks, and make sure your phone is not connected to the drone (these drones accept one client at a time).
2. Double-click `start.bat` (or run `python server.py`). The control panel opens in your browser at `http://127.0.0.1:8765`.
3. The pill at the top should turn green: "Drone responding".

No drone? Test with a fake one: run `python fake_drone.py` in one terminal and `python server.py --host 127.0.0.1` in another.

## Controls

| Key | Action |
| --- | --- |
| `W` / `S` | up / down |
| `A` / `D` | turn left / right |
| Arrow up / down | forward / back |
| Arrow left / right | move left / right |
| `T` / `L` | take off / land |
| `Space` | emergency stop (motors cut immediately) |
| `H` / `C` / `F` | headless mode / gyro calibration / flip |
| `1` `2` `3` | speed 30 / 60 / 100% |
| `Q` | altitude assist on/off |

Axes feel reversed? Use the "invert" checkboxes in the panel.

## Altitude assist (experimental)

The drone reports no altitude, so the app watches the camera image: vertical shift of the scene between frames tells it whether the drone is rising or sinking, and it nudges the throttle (at most 30%) the other way. It switches itself off while you use `W`/`S`, and when the image has too little texture or frames stop arriving.

Calibrate the sign first: hold the drone in your hand with the props removed and lift it. The reading must show `+` (up) when you raise it. If not, tick "invert sign".

Limitations: tilting the drone forward also shifts the image and can look like descending. This is a soft correction, not a real barometer-based hold.

## Safety

- Test with the propellers removed first. The drone obeys any packet it receives.
- Then fly outdoors or in a large room, at 30% speed.
- If the browser tab loses focus or closes, the app returns the sticks to neutral within 0.6 s.
- You use this software at your own risk.

## License

MIT
