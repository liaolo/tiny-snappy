# Walking home to a charging dock: a simulation only

The robot can't do this yet, and the dock isn't decided. `dock.py` finds a printed marker (AprilTag 36h11, black square 80 mm) in the robot's picture
with OpenCV on the computer, without the AI service, and picks one short movement after each look. `simulate.py` tries it.

- **What is real in it:** the marker finder, on drawn 640 x 480 pictures with blur, noise, JPEG and a lens that isn't quite as the program believes.
  Speeds and drift are those of the 24 simulated 18-motor robots, plus 8 % scatter, plus the 60 second rest after 30 seconds of walking.
- **What is missing:** legs meeting the post, rugs, dark rooms, glare, things in the way, the charging contacts, and any real robot.
- **What it needs:** the same room, the marker in view. It has no map. From more than about 50 degrees to the side or beyond about 1.5 m it often
  doesn't see the marker. It then turns once around, stops and says that it needs help.
- It gives up after five tries or ten minutes, so an almost empty battery isn't spent on wandering.

Results of the last run are in `results.txt`; `simulate.py range` shows how far the marker is found.
Straight in front, one flat marker gives a poor angle from far off (about 7 degrees at 1.2 m). A folded card with two markers should be better; that wasn't tried.
