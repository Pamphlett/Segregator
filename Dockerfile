# Segregator (ICRA 2023): global LiDAR point cloud registration with semantic and geometric cues.
# ROS 1 Noetic image, CPU only (no GPU code in the repository).
#
# Build:   docker build -t osrr/pamphlett__segregator:demo .
#          (catkin build uses 3 parallel jobs by default; override with --build-arg JOBS=<n>)
#
# Headless demo (default CMD): registers the bundled KITTI 00 scan pairs (0->20, 0->30, 0->4413)
# with the shipped parameters (but USE_CERT=false, see docker/run_demo.bash) and with G-TRIM
# pruning, plus yaw perturbations and label deterioration of 0->30, and checks every estimate
# against the KITTI 00 ground-truth pose (success = translation error < 2 m and rotation
# error < 5 deg, as in the paper); errors against an ICP-refined ground truth are also printed:
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/pamphlett__segregator:demo
#   -> prints one line per run and finally `[demo] RESULT: PASS|FAIL`.
#   Environment: DEMO_OUT_DIR (logs and CSV; default: a new temporary directory),
#                DEMO_TIMEOUT (seconds per registration, default 300).
#
# Original upstream example with RViz (Linux host with X11):
#          xhost +local:docker
#          docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#              osrr/pamphlett__segregator:demo roslaunch segregator run_segregator.launch
#
# One custom pair (scans and SemanticKITTI-format labels in a mounted folder):
#          docker run --rm -v <data>:/data osrr/pamphlett__segregator:demo \
#              roslaunch /catkin_ws/src/segregator/docker/segregator_headless.launch \
#              data_dir:=/data src_name:=000000 tgt_name:=000030

FROM ros:noetic-perception-focal

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    ROSCONSOLE_STDOUT_LINE_BUFFERED=1 \
    MAKEFLAGS=-j3

# The image's ROS apt source (snapshots.ros.org/noetic/final) answers 403 Forbidden:
# switch to packages.ros.org with the current ROS signing key (needed for catkin_tools).
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git \
        libeigen3-dev libboost-all-dev libgoogle-glog-dev \
        python3-catkin-tools python3-numpy python3-scipy \
        ros-noetic-eigen-conversions ros-noetic-pcl-ros ros-noetic-cv-bridge \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/segregator
WORKDIR /catkin_ws

# Build-time adjustments of the in-image copy (upstream files in the repository are untouched):
#  * pin PMC (fetched by ExternalProject from master) to its last commit before the paper (2022-10-02);
#  * the example reads the scan names/folder from ROS params (defaults = upstream hard-coded
#    000000 -> 000030 in materials/) and stops publishing when /keep_publishing is false,
#    so a headless run terminates after printing the solution.
RUN set -eux; \
    sed -i 's|GIT_REPOSITORY    https://github.com/jingnanshi/pmc.git|&\n        GIT_TAG           16af470353a784352760ec2deea25fa7ed602450|' \
        src/segregator/cmake/pmc.CMakeLists.txt.in; \
    f=src/segregator/examples/segregator_example.cpp; \
    sed -i \
      -e 's|string src_path = project_path + "/materials/000000.bin";|std::string data_dir = nh.param<std::string>("/data_dir", project_path + "/materials");\n  std::string src_name = nh.param<std::string>("/src_name", "000000");\n  std::string tgt_name = nh.param<std::string>("/tgt_name", "000030");\n  std::cout << "Source scan: " << src_name << "  Target scan: " << tgt_name << std::endl;\n  string src_path = data_dir + "/" + src_name + ".bin";|' \
      -e 's|string tgt_path = project_path + "/materials/000030.bin";|string tgt_path = data_dir + "/" + tgt_name + ".bin";|' \
      -e 's|std::string src_label_path = project_path + "/materials/000000.label";|std::string src_label_path = data_dir + "/" + src_name + ".label";|' \
      -e 's|std::string tgt_label_path = project_path + "/materials/000030.label";|std::string tgt_label_path = data_dir + "/" + tgt_name + ".label";|' \
      -e 's|std::cout << "solution is: " << solution << std::endl;|std::cout << std::setprecision(10) << "solution is: " << solution << std::endl;|' \
      -e 's|  while (ros::ok()) {|  while (ros::ok() \&\& nh.param<bool>("/keep_publishing", true)) {|' \
      "$f"; \
    grep -q 'tgt_name + ".label"' "$f"; \
    grep -q 'keep_publishing' "$f"; \
    grep -q 'GIT_TAG' src/segregator/cmake/pmc.CMakeLists.txt.in

RUN . /opt/ros/noetic/setup.sh \
    && catkin init \
    && catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build segregator -j${JOBS} -p1 --no-status --summarize

# Ground truth for the demo's evaluation (KITTI odometry seq. 00 poses and velodyne->camera calibration),
# from public copies at pinned commits: evo's test data and MDGAT-matcher's calib folder.
RUN mkdir -p /opt/kitti_gt \
    && curl -fsSL -o /opt/kitti_gt/00.txt \
       https://raw.githubusercontent.com/MichaelGrupp/evo/d50976ebc62cbcc8c962b1137ac02fb7e903b914/test/data/KITTI_00_gt.txt \
    && curl -fsSL -o /opt/kitti_gt/calib_00.txt \
       https://raw.githubusercontent.com/nubot-nudt/MDGAT-matcher/2990c0dcfca431f97527413cad062ee1ce9b6c6c/KITTI/calib/sequences/00/calib.txt \
    && test "$(wc -l < /opt/kitti_gt/00.txt)" = "4541"

RUN chmod 0755 /catkin_ws/src/segregator/docker/run_demo.bash /catkin_ws/src/segregator/docker/entrypoint.sh \
    && useradd -m -u 1000 segregator
USER segregator
ENV HOME=/home/segregator \
    KITTI_GT_DIR=/opt/kitti_gt

ENTRYPOINT ["/catkin_ws/src/segregator/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/segregator/docker/run_demo.bash"]
