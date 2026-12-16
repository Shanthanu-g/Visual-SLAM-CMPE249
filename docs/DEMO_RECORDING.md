# CMPE 249 video demo

Target runtime **1:50–1:55**. Use two OBS scenes, **Introduction** and **CARLA results**. Keep your face and the full name **Shanthanu Gopikrishnan** visible throughout both scenes. This gives you more than the required minute of on-camera speaking even if you trim the opening and closing.

## Spoken script

### 0:00–0:22 · On camera

“Hi, I’m Shanthanu Gopikrishnan. Our project asks when a bad position estimate actually makes a car leave its lane. We drove the same two-turn route in CARLA with the same steering controller. The first car used the simulator’s true position. The second used the position that ORB-SLAM3 estimated from two cameras.”

### 0:22–0:47 · Show the recorded CARLA comparison

[Switch to **CARLA results**. Play the saved side-by-side clip. Keep your face and name visible.]

“Ground truth is on the left. ORB is on the right. Both started in daylight, then hit the same storm just before the second turn. Watch the map and the lane error on the right. The ORB-driven car drifts out of its lane while the ground-truth car keeps going. ORB still says it has a valid position.”

### 0:47–1:17 · Show the audited storm plot

[Bring up the storm figure. Point to the position-error spike around **30.65 s**, then to the two cross-track traces at **32.60 s**.]

“In our controlled run, the position error went past one meter. Less than two seconds later, the ORB-driven car was 1.31 meters off center. Ground truth was three centimeters off. We ran eleven pairs in total. Ground truth finished all eleven. ORB left the lane six times, and one longer camera blackout made it lose tracking and brake.”

### 1:17–1:52 · On camera

[Switch back to **Introduction**. Keep the name visible.]

“Night alone and rain alone both finished. Together, they caused a departure. We also checked whether ORB was falling behind. Over the same interval, the pose response averaged 21 milliseconds in daylight and 12 in the storm. We don’t know why it ran faster. What we measured was a fast answer that still put the car outside its lane. That’s why we checked the path the car actually drove alongside the tracker’s status.”

## Record in OBS when ready

1. Run `powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\record_demo.ps1` from the project root. It opens the CARLA replay and the report figure for capture.
2. In OBS, create **Introduction** with **Video Capture Device**, **Audio Input Capture**, and **Text (GDI+)** containing your full name. Duplicate the scene as **CARLA results**. Add a **Window Capture** for the video player and one for the storm figure. Put the face and name above the captures in the source list. Use the eye toggles or separate scenes for video and plot. Keep the face large enough to recognize on playback.
3. Pause the replay at the start. Use **Start Recording** when you are ready. Play the clip at 0:22 and switch to the plot at 0:47. Use **Stop Recording** after the closing line. You can assign shortcut keys under **Settings → Hotkeys**. Do a short mic and capture check, then record the full take.
4. Verify that the export is at most **2:00** and includes at least **1:00 of visible, named, on-camera speaking**. Upload to YouTube as Public or Unlisted, or Google Drive with viewing enabled for the link or SJSU. Open the published link from a separate browser session before adding it to the submission.

The clip shows the earlier live urban pilot. The plot and spoken measurements come from the fixed-step study. For a fresh interactive run, use `scripts/watch_carla.ps1 -Urban storm` and select the CARLA window in OBS. The saved clip makes the recording independent of simulator startup time. [OBS Window Capture](https://obsproject.com/kb/window-capture-sources) · [OBS recording guide](https://obsproject.com/kb/standard-recording-output-guide)

## Submission

Use the [published repository](https://github.com/Shanthanu-g/Visual-SLAM-CMPE249) and put the hosted video link beside the repository link at the top of the compiled conference-format report or in Canvas. The report should include the controlled comparison, weather ablations, failure timeline, scope limits and vector figures. The report evidence starts with the [protocol](experiment_protocol.md) and [urban study](urban_failures.md).
