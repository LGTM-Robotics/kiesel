#!/bin/bash
# Record a drive on the robot into ~/bags/<robot>_<YYYY-MM-DD_HH-MM-SS>/ as a rosbag (.mcap), named like the recordings of logboy, so
# bagman can manage them. With the ZED 2i including the left and right image (AV1, 30 fps) and the depth (PNG without loss, 10 fps):
# open formats, about 5 MB/s in total.
#   ros2 run kiesel_base record.sh [--svo] [robot name]      Ctrl+C stops it. A lost SSH connection does too: use tmux to keep recording.
# --svo also records zed.svo2, the format of the ZED SDK, e.g. to compute the depth again with another depth model.
with_svo=false robot=kiesel
for a in "$@"; do
    case $a in
        --svo) with_svo=true ;;
        -*) echo "usage: record.sh [--svo] [robot name]"; exit 1 ;;
        *) robot=$a ;;
    esac
done
dir=$HOME/bags/${robot}_$(date +%Y-%m-%d_%H-%M-%S)
mkdir -p ~/bags
svo=false ok=false refused=false bag=

finish() {                    # also on an error or a lost connection: the ZED node would record until the disk is full
    trap '' INT TERM HUP PIPE
    trap - EXIT
    [ -n "$bag" ] && kill -INT "$bag" 2>/dev/null
    for _ in $(seq 60); do    # writing the rest can take a while
        [ -n "$bag" ] && kill -0 "$bag" 2>/dev/null || break
        [ -d "$dir" ] || kill -INT "$bag" 2>/dev/null   # not even started yet: it may not have heard the first one
        sleep 0.5
    done
    [ -n "$bag" ] && kill -KILL "$bag" 2>/dev/null
    if $svo; then
        if timeout 20 ros2 service call /camera/zed/stop_svo_rec std_srvs/srv/Trigger | grep -q "success=True"; then
            echo "SVO stopped"
        else
            echo "WARNING: could not stop the SVO recording, check $dir/zed.svo2 and restart the ZED node if the file keeps growing"
        fi
    fi
    du -sh "$dir"
    exit
}
trap finish EXIT
trap exit INT TERM HUP

(trap '' HUP                  # a lost connection must not kill it before the bag is complete; finish() stops it
 exec ros2 bag record -s mcap -o "$dir" /scan /odom /odom/wheel /imu/data /cmd_vel_checked /nav/cmd_vel /nav/state /nav/goal_pose /plan /map /localized /robot_pose /base/beat /tf /tf_static /robot_description \
    /camera/left/video /camera/right/video /camera/depth/compressedDepth /camera/zed/left/color/rect/camera_info \
    /camera/zed/right/color/rect/camera_info /camera/zed/odom /camera/zed/imu/data) &
bag=$!
for _ in $(seq 20); do [ -d "$dir" ] && break; sleep 0.5; done     # ros2 bag creates the folder

$with_svo && for _ in 1 2 3 4 5; do        # the ZED node takes a while to start, and discovery too
    if ros2 service list | grep -qx /camera/zed/start_svo_rec; then
        svo=true              # from here on it is stopped at the end, even if the answer to the start gets lost
        answer=$(timeout 20 ros2 service call /camera/zed/start_svo_rec zed_msgs/srv/StartSvoRec \
            "{compression_mode: 2, svo_filename: '$dir/zed.svo2'}")   # 2 = H.265
        case $answer in
            *success=True*) ok=true ;;
            *success=False*) svo=false refused=true ;;   # e.g. another recording is running: do not stop that one
        esac
        break
    fi
    sleep 1
done
if $ok; then echo "SVO recording to $dir/zed.svo2"
elif $refused; then echo "WARNING: the ZED refused to record (is another recording running?), recording the rosbag only"
elif $svo; then echo "WARNING: no answer from the ZED, check $dir/zed.svo2"
elif $with_svo; then echo "WARNING: no ZED found, recording the rosbag only"
fi

wait "$bag"
