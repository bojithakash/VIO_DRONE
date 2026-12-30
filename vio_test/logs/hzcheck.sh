source ~/vio_test/ws/install/setup.bash
for t in "$@"; do echo "$t: $(timeout 7 ros2 topic hz $t 2>&1 | grep 'average rate' | tail -1)"; done
