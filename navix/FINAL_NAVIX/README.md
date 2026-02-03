# NaviX - Autonomous Line-Following Navigation Robot

Hey there! Welcome to NaviX, an intelligent navigation robot that can autonomously navigate through a mapped environment to reach specific destinations. Think of it as a miniature self-driving delivery system that follows black lines and makes smart decisions at junctions.

## What Does This Thing Do?

NaviX is basically a small robot that can:
- Follow black lines on the floor with precision
- Recognize AprilTag markers at junctions to know where it is
- Navigate through a network of paths to reach destinations labeled A through F
- Avoid obstacles in its path using a distance sensor
- Be controlled remotely through a web interface on your phone or computer

The cool part? You just tell it where to go (say, "Go to point D"), and it figures out the route, makes the correct turns at junctions, and gets there on its own.

## How It Works

The robot uses a pretty clever combination of sensors and planning:

1. **Two IR sensors** act like eyes, detecting the black line underneath
2. **A LiDAR distance sensor** watches for obstacles ahead
3. **A HuskyLens camera** reads AprilTag markers at junctions (like reading street signs)
4. **An OLED display** shows you what the robot is thinking
5. **A web server** lets you control it from your phone

The navigation works using a pre-programmed map. The robot knows that certain AprilTag IDs at junctions mean specific directions. When it sees those tags, it knows whether to go left, right, or straight to reach your chosen destination.

## Hardware You'll Need

Here's what I used to build this:

### Core Components
- **ESP32 development board** (the brain)
- **Dual IR line sensors** (these detect the black line)
- **VL53L0X LiDAR sensor** (measures distance to obstacles)
- **HuskyLens camera** (reads AprilTags at junctions)
- **SSD1306 OLED display** (128x64, SPI version)
- **L298N motor driver** or similar dual H-bridge
- **Two DC motors** with wheels
- **Buzzer** (for audio feedback)
- **Robot chassis** with caster wheel

### Other Stuff
- Power supply (I recommend 7.4V LiPo battery)
- Jumper wires (lots of them!)
- Black electrical tape (for making the line path)
- Printed AprilTags (IDs 2-13, you can generate these online)

## Wiring Everything Up

This part can be a bit tedious, but here's how everything connects to the ESP32:

### Motor Driver
- IN1 → GPIO 2
- IN2 → GPIO 4
- IN3 → GPIO 13
- IN4 → GPIO 12

### Sensors
- IR Left → GPIO 5
- IR Right → GPIO 15
- Buzzer → GPIO 33

### HuskyLens (UART)
- RX → GPIO 16
- TX → GPIO 17

### VL53L0X LiDAR (I2C)
- SDA → GPIO 21
- SCL → GPIO 22

### OLED Display (SPI)
- DC → GPIO 25
- CS → GPIO 26
- RESET → GPIO 27

Don't forget to connect all the GND pins together and power everything appropriately!

## The Track Layout

The robot navigates through a junction-based map that looks something like this:

```
        F --- [J3] --- E
              |
        D --- [J2] --- B
              |
        C --- [J1] --- A
              |
            START
```

Each junction (J1, J2, J3) has four AprilTags positioned around it:
- **Junction 1**: Tags 2, 3, 4, 5
- **Junction 2**: Tags 6, 7, 8, 9
- **Junction 3**: Tags 10, 11, 12, 13

The robot starts at the bottom and can navigate to any destination (A-F) by following the programmed paths.

## Setting It Up

### 1. Install Arduino IDE and Libraries

You'll need these libraries (install via Arduino Library Manager):
- Adafruit GFX Library
- Adafruit SSD1306
- Adafruit VL53L0X
- HUSKYLENS (by kendryte)
- WiFi (built-in for ESP32)
- WebServer (built-in for ESP32)

### 2. Configure WiFi

Open the code and find these lines near the top:

```cpp
const char* ssid = "______";
const char* password = "_____";
```

Replace them with your actual WiFi network name and password.

### 3. Upload the Code

- Select "ESP32 Dev Module" as your board
- Choose the correct COM port
- Hit upload!

### 4. Create Your Track

Use black electrical tape on a light-colored floor to create your line paths. Make sure:
- Lines are about 2-3 cm wide
- Junctions are clear crosses or T-intersections
- AprilTags are printed and positioned correctly at each junction
- The start position is clearly marked

## Using the Robot

Once everything is powered up:

1. The robot will connect to WiFi and show its IP address on the OLED screen
2. Open a web browser on your phone or computer
3. Go to the IP address shown (something like `192.168.1.123`)
4. You'll see a clean web interface with buttons A through F
5. Click any destination button
6. Watch the robot navigate autonomously!

The web interface also shows you real-time status including:
- Current state (following line, at junction, etc.)
- Distance to obstacles
- IR sensor readings
- Detected AprilTags

## Understanding the States

The robot operates as a state machine with these modes:

- **WAITING_DESTINATION**: Chilling, waiting for you to pick where to go
- **FOLLOW_LINE**: Actively following the black line
- **AT_JUNCTION**: Stopped at a junction, scanning for tags
- **EXECUTE_TURN**: Making a turn (left, right, or continuing straight)
- **AVOID_OBSTACLE**: Oh no, something's in the way!
- **SEARCH_LINE**: Lost the line, spinning to find it again
- **REACHED_DESTINATION**: Made it! Time to celebrate with some beeps

## Tuning and Calibration

You might need to adjust these values based on your setup:

```cpp
#define BASE_SPEED 120              // Normal driving speed
#define TURN_SPEED 90               // Speed during turns
#define OBSTACLE_STOP_DIST 250      // Stop if obstacle within this distance (mm)
#define LINE_FOLLOW_SPEED_DIFF 20   // Speed adjustment for gentle corrections
```

If the robot is:
- **Too slow**: Increase `BASE_SPEED`
- **Overshooting turns**: Decrease turn delay in `turnLeft90()` and `turnRight90()`
- **Wobbling on the line**: Adjust `LINE_FOLLOW_SPEED_DIFF`
- **Not detecting obstacles**: Increase `OBSTACLE_STOP_DIST`

## Troubleshooting

**Robot doesn't connect to WiFi**
- Double-check your SSID and password
- Make sure you're on a 2.4GHz network (ESP32 doesn't support 5GHz)
- Try moving closer to the router

**Can't see AprilTags**
- Make sure HuskyLens is in Tag Recognition mode
- Tags should be well-lit and clearly visible
- Try adjusting the HuskyLens focus

**Robot keeps losing the line**
- Check that the black tape contrasts well with the floor
- IR sensors might need calibration (adjust mounting height)
- Slow down the `BASE_SPEED`

**Motors not moving**
- Verify all motor driver connections
- Check that the motor power supply has enough current
- Test motors individually

## Future Improvements

Some ideas I'm thinking about for version 2:
- Dynamic path planning (calculate routes on-the-fly)
- Multi-robot coordination
- Return-to-start functionality
- Battery level monitoring
- Faster junction detection
- Mobile app instead of web interface

## License

This project is open source. Feel free to use it, modify it, and share it. If you build something cool with it, I'd love to hear about it!

## Credits

Built with lots of coffee and debugging sessions. Thanks to the Arduino and ESP32 communities for all the helpful libraries and documentation.

---

**Note**: This is a learning project and definitely has room for optimization. The turn timing is currently based on fixed delays, which works but isn't the most elegant solution. In a production system, you'd want encoder feedback on the motors for more precise movement. But hey, it works, and that's what matters!

If you have questions or run into issues, feel free to open an issue or reach out. Happy building! 🤖
