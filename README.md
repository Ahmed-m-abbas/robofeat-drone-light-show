# Drones draw with light

The complete code from the RoboFeat video **"Program Your Own Drone Light Show | Webots Python Tutorial"**.
One Python file flies up to twelve drones in the free simulator Webots. They write your word, or draw a robot face, with light.

## What you need
- Python 3 (tested with 3.13.3). On Windows, tick "Add python.exe to PATH".
- [Webots R2027a](https://cyberbotics.com). Tested on Windows.
- The folder `protos` from here: `Code` > `Download ZIP`, then extract it.

## Run it
1. In Webots, make a new project with a new world. No background picture and no light are needed.
2. Copy the folder `protos` into your project.
3. Press the button `IMPORTABLE EXTERNPROTO`, then `Insert new` > `PROTO nodes (Current Project)` > `OpenCrazyflie` > `Insert`.
4. Set `WorldInfo` > `basicTimeStep` to `8`.
5. Click `Background`, press +, and add `Base nodes` > `Robot`. Set its `supervisor` to `TRUE`.
6. Put `light_show.py` in `controllers/light_show/` inside your project, and set the Robot's `controller` to `light_show`.
7. Save the world, press Reset, then Run.

You should see `ROBOFEAT: 20 seconds, up to 11 cm off the line, 0 lost`.

## Try this
Change the numbers at the top of the file:
| Setting | What we measured |
|---|---|
| `WORD = "LOGO"` | ten drones, 15 seconds, 9 cm off the line |
| `WORD = "LOGO"`, `TOGETHER = False` | two drones crash, the face breaks |
| `BRAKE = False` | 32 cm off the line |
| `WORD = "I"`, `CALM = 0` | the drone swings two metres to each side |
| `WIND = 0.13` | 120 cm off the line, 0 of 8 lost |
| `WIND = 0.14` | 6 of 8 are not in their place at the end |

`WORD` takes the letters A to Z. We tested up to 12 letters.

## Credits
Simulator: Webots by Cyberbotics (Apache 2.0). Drone shapes: Bitcraze, Crazyflie 2.1, MIT licence (`protos/meshes/LICENSE-bitcraze.txt`).
Not made, sponsored or endorsed by Bitcraze or Cyberbotics. A simulation: not tested on real drones.
