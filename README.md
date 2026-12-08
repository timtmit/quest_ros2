# quest_ros2

ros2_control hardware interface + broadcaster for the Meta Quest controllers (poses and buttons, read over ADB).

Topics of `oculus_broadcaster`, per controller (`left`, `right`):
- `~/<side>/pose` (`PoseStamped`): one per headset sample, only while the cameras track the controller, stamped
  with the headset emit time.
- `~/<side>/twist` (`TwistStamped`): controller velocity (IMU) of the same sample, same stamp, published just
  before the pose.
- `~/<side>/joy` (`Joy`): buttons and axes, every controller manager cycle.

## Build

The C++ ADB reader comes from the `oculus_reader` submodule (`third_party/`, ignored by colcon and built
inside `oculus_hardware_interface`), so clone with submodules:

```bash
git clone --recursive https://github.com/timtmit/quest_ros2.git
# already cloned: git submodule update --init
```

`vcs import --recursive` does the same. Git LFS is not needed to build.

## Headset setup (once per headset)

The reader needs the `com.rail.oculus.teleop` APK on the Quest; the driver does not install it.

1. Enable developer mode on the Quest, plug it in USB and accept the debugging prompt in the headset.
2. Fetch the APK (stored with Git LFS, ~10 MB; the clone only has a pointer), on a machine with `git-lfs`:
   ```bash
   cd third_party/oculus_reader && git lfs pull
   ```
3. Install it (`adb` is in the mantis Docker image):
   ```bash
   adb devices   # the Quest must be listed as "device", not "unauthorized"
   adb install third_party/oculus_reader/oculus_reader/APK/teleop-debug.apk
   ```
