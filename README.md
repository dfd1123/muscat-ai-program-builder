# AI Program Builder

Describe the motion you want, by typing or speaking, and the AI builds the robot program and puts it on the Program page. Instead of dragging commands in one by one, you say "Move between P1 and P2, 3 times".

- Works with robot arms, AMRs, and robots that combine both.
- It never moves the robot. It only builds the program; you run it yourself on the Program page.
- Before a program goes in, it is checked for syntax, for poses the robot can reach, and for collisions with the robot's own body.

![A program for two arms built from a single request](assets/screenshots/result.en.png)

## Getting started

1. **Open a program on the Program page first.** Without an open program there is nowhere to put the result.
2. Press the **AI Program** button in the top toolbar. The same chat is also available in the **AI Program** tab of the Program page's monitor area.
3. When the status shows **Ready**, type the motion you want and press <kbd>Enter</kbd>. <kbd>Shift</kbd>+<kbd>Enter</kbd> starts a new line.
4. A moment later the answer arrives and the program appears in the Program page tree ("Applied to the program tree").
5. **Save it yourself on the Program page.** The plugin only puts the program in the tree; it does not save it.

If this is your first time, try one of the examples under **Try one of these** on the empty screen. They match the kind of robot that is connected.

![The panel when first opened](assets/screenshots/start.en.png)

## Things to say

| What you want | Example |
|---|---|
| Wait, log | Wait 2 seconds, then write 'start' to the log |
| Variables and loops | Set cnt to 0, then repeat 10 times adding 1 each time |
| Moving between points | Move between pin points P1 and P2, 3 times |
| Going home | Go home first, and wait 2 seconds at the end |
| Subroutine | Load a saved program as a subroutine and run it |
| AMR move | Load the map, initialize the position, then move to a goal |
| AMR patrol, docking | Go back and forth between two goals 5 times / Dock at the charging station when the job is done |
| Several arms | Move the right arm home, then move the left arm home / Move both arms home at the same time |

To be understood better:

- Give positions as **distance and height in numbers** and the pose is calculated faster. (e.g. "400 mm forward, 300 mm high")
- Call pin points, variables and saved programs **by their exact names**.

## Asking for changes

Keep talking in the same chat and only that part changes.

- "A bit slower"
- "Make it repeat twice"
- "Add a 2 second wait at the end"

You can also edit the program directly on the Program page. On the next request the AI works from the program that is in the tree at that moment.

## Speaking instead of typing

Speak **while holding** the microphone button; the message is sent as soon as you let go.

- The first time, the browser asks for microphone permission. Allow it.
- The microphone button appears only in a browser with speech recognition (such as Chrome), on a page opened over HTTPS or localhost. It does not appear in the Muscat desktop app.

## Using the robot's current pose

When a request needs a real pose, such as "remember where the robot is now and move there", the AI asks you to move the robot to the position you want. Move the robot yourself, then press **Use current pose**: that pose (joint values and TCP pose) is read and put into the program.

## Progress and stopping

While a request is being handled, the panel shows what is happening (calculating the pose, writing the program, checking collisions and syntax, and so on). Requests that need pose calculation take longer.

![A request in progress: steps, elapsed time and the stop button](assets/screenshots/progress.en.png)

- The **Stop** button ends the work and restores the program from before the request.
- You may close the panel while a request runs. When it finishes, the program goes onto the Program page and a notification appears.

## Managing chats

- **New chat**: start over from the beginning.
- **Previous chats**: reopen or delete a saved chat. Chats are saved in this browser, per robot.
- Moving to another program or another task starts a new chat automatically.

## Troubleshooting

| What the screen shows | What to do |
|---|---|
| The AI connection is not set up. Contact your administrator | The AI connection details have not been set on the robot. Tell your administrator. |
| Open a program on the Program page first | Open a program on the Program page and ask again. |
| The answer did not arrive. Please send it again | Send the same request again. If it keeps happening, check the network connection. |
| The status stays on "Connecting…" | The plugin is still starting. If it does not change after a while, turn the plugin off and on again. |
| Please allow microphone access | Allow the microphone in the site settings of the browser's address bar. |
| The plugin was updated | Press **Reload** to open the new version. |

## Good to know

- Your requests and programs are sent to the AI service (Claude). An internet connection is required.
- The program is written by an AI. Review it on the Program page before running it, and run it at low speed the first time.
- The check only covers collisions with the robot itself. Collisions with surrounding equipment or workpieces are yours to check.
