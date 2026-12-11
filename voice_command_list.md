# Voice Command List

Reference list of DF2301Q wake words, custom command slots, fixed commands,
and learning commands with their IDs. The robot arm uses fixed commands 27
and 30 for pan, and custom slots 5–10 for lift, reach, and claw control.

## Wake-up words

| Command | ID |
| --- | ---: |
| Wake-up words for learning | 1 |
| Hello robot | 2 |

## Commands for learning

| Command | ID |
| --- | ---: |
| The first custom command | 5 |
| The second custom command | 6 |
| The third custom command | 7 |
| The fourth custom command | 8 |
| The fifth custom command | 9 |
| The sixth custom command | 10 |
| The seventh custom command | 11 |
| The eighth custom command | 12 |
| The ninth custom command | 13 |
| The tenth custom command | 14 |
| The eleventh custom command | 15 |
| The twelfth custom command | 16 |
| The thirteenth custom command | 17 |
| The fourteenth custom command | 18 |
| The fifteenth custom command | 19 |
| The sixteenth custom command | 20 |
| The seventeenth custom command | 21 |

## Fixed command words

| Command | ID |
| --- | ---: |
| Go forward | 22 |
| Retreat | 23 |
| Park a car | 24 |
| Turn left ninety degrees | 25 |
| Turn left forty-five degrees | 26 |
| Turn left thirty degrees | 27 |
| Turn right forty-five degrees | 29 |
| Turn right thirty degrees | 30 |
| Shift down a gear | 31 |
| Line tracking mode | 32 |
| Light tracking mode | 33 |
| Bluetooth mode | 34 |
| Obstacle avoidance mode | 35 |
| Face recognition | 36 |
| Object tracking | 37 |
| Object recognition | 38 |
| Line tracking | 39 |
| Color recognition | 40 |
| Tag recognition | 41 |
| Object sorting | 42 |
| Qr code recognition | 43 |
| General settings | 44 |
| Clear screen | 45 |
| Learn once | 46 |
| Forget | 47 |
| Load model | 48 |
| Save model | 49 |
| Take photos and save them | 50 |
| Save and return | 51 |
| Display number zero | 52 |
| Display number one | 53 |
| Display number two | 54 |
| Display number three | 55 |
| Display number four | 56 |
| Display number five | 57 |
| Display number six | 58 |
| Display number seven | 59 |
| Display number eight | 60 |
| Display number nine | 61 |
| Display smiley face | 62 |
| Display crying face | 63 |
| Display heart | 64 |
| Turn off dot matrix | 65 |
| Read current posture | 66 |
| Read ambient light | 67 |
| Read compass | 68 |
| Read temperature | 69 |
| Read acceleration | 70 |
| Reading sound intensity | 71 |
| Calibrate electronic gyroscope | 72 |
| Turn on the camera | 73 |
| Turn off the camera | 74 |
| Turn on the fan | 75 |
| Turn off the fan | 76 |
| Turn fan speed to gear one | 77 |
| Turn fan speed to gear two | 78 |
| Turn fan speed to gear three | 79 |
| Start oscillating | 80 |
| Stop oscillating | 81 |
| Reset | 82 |
| Set servo to ten degrees | 83 |
| Set servo to thirty degrees | 84 |
| Set servo to forty-five degrees | 85 |
| Set servo to sixty degrees | 86 |
| Set servo to ninety degrees | 87 |
| Turn on the buzzer | 88 |
| Turn off the buzzer | 89 |
| Turn on the speaker | 90 |
| Turn off the speaker | 91 |
| Play music | 92 |
| Stop playing | 93 |
| The last track | 94 |
| The next track | 95 |
| Repeat this track | 96 |
| Volume up | 97 |
| Volume down | 98 |
| Change volume to maximum | 99 |
| Change volume to minimum | 100 |
| Change volume to medium | 101 |
| Play poem | 102 |
| Turn on the light | 103 |
| Turn off the light | 104 |
| Brighten the light | 105 |
| Dim the light | 106 |
| Adjust brightness to maximum | 107 |
| Adjust brightness to minimum | 108 |
| Increase color temperature | 109 |
| Decrease color temperature | 110 |
| Adjust color temperature to maximum | 111 |
| Adjust color temperature to minimum | 112 |
| Daylight mode | 113 |
| Moonlight mode | 114 |
| Color mode | 115 |
| Set to red | 116 |
| Set to orange | 117 |
| Set to yellow | 118 |
| Set to green | 119 |
| Set to cyan | 120 |
| Set to blue | 121 |
| Set to purple | 122 |
| Set to white | 123 |
| Turn on ac | 124 |
| Turn off ac | 125 |
| Increase temperature | 126 |
| Decrease temperature | 127 |
| Cool mode | 128 |
| Heat mode | 129 |
| Auto mode | 130 |
| Dry mode | 131 |
| Fan mode | 132 |
| Enable blowing up & down | 133 |
| Disable blowing up & down | 134 |
| Enable blowing right & left | 135 |
| Disable blowing right & left | 136 |
| Open the window | 137 |
| Close the window | 138 |
| Open curtain | 139 |
| Close curtain | 140 |
| Open the door | 141 |
| Close the door | 142 |

## Learning-related commands

| Command | ID |
| --- | ---: |
| Learning wake word | 200 |
| Learning command word | 201 |
| Re-learn | 202 |
| Exit learning | 203 |
| I want to delete | 204 |
| Delete wake word | 205 |
| Delete command word | 206 |
| Exit deleting | 207 |
| Delete all | 208 |

## Create a custom wake word

The DF2301Q supports one learned wake word. Train it in a quiet place with
the module powered and its speaker audible so you can follow its prompts.

1. If a custom wake word has already been learned, say **"Hello robot"**,
   then **"I want to delete"** and **"Delete wake word"**. Follow the
   module's prompts. This removes the previously learned wake word.
2. Say **"Hello robot"** and wait for the module to respond.
3. Say **"Learning wake word"**.
4. When prompted, say your new wake phrase, such as **"Hello Jarvis"**.
   Repeat the same phrase twice more when prompted.
5. Wait for the module to confirm learning is complete, then say your new
   wake phrase and check for a response.

## Add a custom command

The sensor supports up to 17 custom command slots (IDs 5–21). Learning is
performed on the sensor, not by editing the Arduino sketch.

1. Power the module, ensure its speaker is audible, and use a quiet space.
2. Say **"Hello robot"** or your learned wake phrase and wait for a response.
3. Say **"Learning command word"**.
4. At the prompt, say your desired command. Repeat it twice more when
   prompted, then wait for the module to confirm it was learned.
5. Follow the prompts to teach additional commands, or say **"Exit learning"**
   to finish. If the module requires previously learned commands to be deleted
   before a new learning session, use **"I want to delete"**, then
   **"Delete command word"** only if you intend to erase them.
6. Put the robot controller in ACTIVE mode using D2, open the Serial Monitor at
   9600 baud, wake the sensor, and say the new command. Note the reported ID;
   IDs 5–10 control lift, reach, and claw as described in the
   [README](./readme.md); other custom IDs are logged without arm movement.

See the [DFRobot product documentation](https://www.dfrobot.com/product-2665.html)
and this [learning-mode walkthrough](https://www.hackster.io/maheshyadav216/getting-started-with-dfrobot-voice-recognition-sensor-e29488)
for further details.
