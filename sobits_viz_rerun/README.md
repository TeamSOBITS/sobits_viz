<a name="readme-top"></a>

# sobits_viz_rerun

Streams a TeamSOBITS robot's cameras, transforms and robot model into the
[Rerun](https://rerun.io) viewer.

Rerun does not speak ROS, so this package provides a node that subscribes to the
usual topics, converts each message and logs it to a Rerun stream. The result
is a single viewer showing the robot's camera streams as 2D images, the same
images projected into 3D as camera frustums, depth clouds from any depth
camera, the robot model posed by `/tf`, and every joint plotted over time. The
cameras, joint groups, lidars and topics come from the robot's descriptor; see
[Supported robots](#supported-robots) below.

| What | Where it ends up in Rerun |
| --- | --- |
| descriptor `sensors.cameras` colour and depth | `cameras/<name>/color`, `cameras/<name>/depth` |
| `/tf`, `/tf_static` | `tf/<frame>`, `tf_static/<frame>` |
| descriptor `sensors.lidars` scans | `lidars/<name>/scan`, points in the scanner's frame |
| `joint_states` | `joints/position/<joint>`, `joints/velocity/<joint>`, `joints/effort/<joint>`, each only when a plot tab shows it |
| `odom` | `odom/velocity/linear_x`, `linear_y`, `speed`, `angular_z`; `odom/position/x`, `y`, `yaw` when the Base tab plots them |
| group `command_topic`s, `mobile_base.command_topic` | `joints/command/<series>/<joint>`, `odom/command/*`, when a tab plots commands |
| `robot_description` | `urdf/` |

<p align="right">(<a href="#readme-top">back to top</a>)</p>

## Supported robots

| Robot | `robot_name` | Bringup for testing | Notes |
| --- | --- | --- | --- |
| SOBIT HOME | `sobit_home` | `ros2 launch sobit_home_bringup sim_minimal.launch.py headless:=true use_rviz:=false` | Wrist cameras name their frame `hand_*_camera_optical_frame`; five `.dae` covers fail Rerun's COLLADA reader |
| SOBIT LIGHT | `sobit_light` | `ros2 launch sobit_light_bringup sim_minimal.launch.py headless:=true use_rviz:=false enable_moveit:=false` | TF frames are prefixed `sobit_light/` by default, which the bridge strips |
| SOBIT PRO | `sobit_pro` | `ros2 launch sobit_pro_bringup sim_minimal.launch.py headless:=true` | TF frames are prefixed `sobit_pro/` by default, which the bridge strips; head, hand and plate RGB-D cameras |

<p align="right">(<a href="#readme-top">back to top</a>)</p>

## Requirements

The viewer binary comes from the Rerun Python package and has to match the SDK
version this node is built against (0.37.2). `sobits_viz/install.sh` installs
it, or you can do it by hand:

```sh
$ python3 -m pip install --break-system-packages rerun-sdk==0.37.2
$ rerun --version    # expect rerun-cli 0.37.2
```

The C++ SDK itself is downloaded by CMake during the first build. That build
also compiles a minimal Apache Arrow from source and takes several minutes; any
later build reuses it. To build without network access, point CMake at a local
copy of the SDK archive:

```sh
$ colcon build --packages-select sobits_viz_rerun \
    --cmake-args -DRERUN_CPP_URL=/path/to/rerun_cpp_sdk.zip
```

> [!NOTE]
> If `lerobot` is installed in the same Python environment it pins an older
> `rerun-sdk`. Upgrading to 0.37.2 for the viewer will make pip report that
> conflict. This node does not use the Python package, but `lerobot`'s own Rerun
> logging may need a separate environment.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

## Launch and Usage

Start the robot first, in simulation or on the real hardware, then the bridge.
`robot_name` is required; it selects the robot's folder under `config/`.

```sh
# Simulation, SOBIT HOME
$ ros2 launch sobit_home_bringup sim_minimal.launch.py
$ ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_home use_sim_time:=true

# Real robot, SOBIT HOME
$ ros2 launch sobit_home_bringup real_minimal.launch.py
$ ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_home
```

Where the viewer runs is a launch argument; what is shown is the robot's
parameter file, `config/<robot_name>/<robot_name>.yaml`.

### Where the viewer runs

| --- | --- |
| `spawn` (default) | Opens a viewer window next to the node. Needs a display. The bridge hosts the stream and the viewer connects back to it, so no data is lost while the viewer starts. |
| `web` | Serves the viewer as a web page on port 9090 and prints the URL to open; it carries the two sources the page must connect to, so open that URL and not the bare port. Works for a short look, not for watching. The browser viewer is 32-bit WebAssembly with a fixed 2.3 GiB ceiling that no argument raises ([rerun#11699](https://github.com/rerun-io/rerun/issues/11699)); at this data volume it reaches it within a minute or two, its garbage collector finds nothing to free, and the module crashes (`RuntimeError: unreachable`), which looks like a frozen page. Lower rates only delay it; Firefox grew past 20 GB instead. Use `spawn` on a display. Open the page soon after launching: the bridge replays everything it has buffered to a late viewer. |
| `connect` | Streams to a viewer that is already running, locally or on your laptop (`rerun --port 9876 <robot>.rbl`, then `connect_url:=rerun+http://<viewer-host>:9876/proxy`). Start the viewer first: anything logged before it accepts the connection is discarded. |
| `serve` | Hosts the data in this process, buffered, for a viewer you start yourself — on the robot or on your laptop: `rerun --connect rerun+http://<robot>:9876/proxy <robot>.rbl`. The `--connect` matters: `rerun <uri>` alone takes a listening bridge for a viewer and streams into it instead of opening a window. The remote option that works. |

```sh
# Browser viewer, useful over SSH; open the "connect at" URL it prints
$ ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_home viewer_mode:=web

# Viewer on your laptop, bridge on the robot
$ rerun --serve-web                      # on the laptop
$ ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_home \
      viewer_mode:=connect connect_url:=rerun+http://<laptop-ip>:9876/proxy
```

Nothing is written to disk: this package shows the robot live, it does not
archive it. Rerun's own viewer can save what it holds (File → Save) if a
snapshot is ever wanted.

### Arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot_name` | required | Names the robot's folder, `config/<robot_name>/`, and its topic namespace |
| `robot_descriptor` | resolved by sobits_robot_descriptor (`<robot>_description/config/<robot>.robot.yaml`) | The `<robot>.robot.yaml` describing the robot; set it to a path to bridge a robot from a file that is not installed |
| `robot_params` | `config/<robot_name>/<robot_name>.yaml` | The robot's `app_id`, sink and `views` |
| `blueprint` | `''` | A layout to use as it is; the views file is not read and nothing is generated |
| `output` | `''` | Where the generated layout is written; empty writes a temporary file |
| `robot_description_topic` | `robot_description` | Where `robot_state_publisher` latches the URDF, under `/<robot_name>/` unless it starts with `/` |
| `enable_frame_prefix` | `true` | Strip `frame_prefix` from every frame id the drivers send |
| `frame_prefix` | the descriptor's `<namespace>/` | The prefix to strip |
| `urdf_path` | `''` | Where the description is written, for opening in a viewer by hand when `embed_urdf` is off |
| `use_sim_time` | `false` | Set this to `true` in simulation |
| `prefix` | `''` | Command the bridge and viewer run under, e.g. `taskset -c 0-3` to pin them to those cores |
| `viewer_mode` | `spawn` | See the table above |
| `grpc_port` | `9876` | Port the bridge and viewer talk over |
| `connect_url` | `rerun+http://127.0.0.1:9876/proxy` | Viewer to stream to in `connect` mode |
| `web_port` | `9090` | Port the browser viewer is served on; the page's own gRPC server, which holds the layout, takes `grpc_port + 1` |

The streams and the views are not launch arguments: they are the robot's
parameter file, `config/<robot_name>/<robot_name>.yaml`.
| `memory_limit` | `10%` | Viewer memory ceiling, as a size or a share of total RAM. The viewer holds decoded frames, far more than the wire carries, so a ceiling near total RAM starves the machine. |

### Describing another robot

The robot is described by its `<robot>.robot.yaml` descriptor, which names
every camera stream, lidar, joint group, frame and topic. The launch file
resolves it from `robot_name` through
[sobits_robot_descriptor](https://github.com/TeamSOBITS/sobits_robot_descriptor):
`SOBITS_ROBOT_DESCRIPTOR_PATH` first, then
`<robot>_description/config/<robot>.robot.yaml`. Point `robot_descriptor` at a
file to override it:

```sh
$ ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_light \
      robot_descriptor:=/path/to/sobit_light.robot.yaml
```

Each camera's `color` and `depth` streams become their own views, each taking
only the `camera_info` stamped with its stream `frame`. The depth colormap spans
the depth stream's `range_m` unless `depth.colormap_range_m` says otherwise, and
topics are made absolute under the descriptor's `namespace`, which is also the
default `frame_prefix`.

A new robot takes a descriptor in its description package (`ros2 run
sobits_robot_descriptor new_robot --robot-id <robot>`) and
`config/template/template.yaml` here, copied to `config/<robot>/<robot>.yaml`.
Fill in the `<...>` placeholders and launch with `robot_name:=<robot>`; the
layout is built from that file. If no descriptor resolves, the launch file
stops and lists every path it tried.

Everything else a robot needs, its `app_id`, where the data goes and its
`views`, is in `config/<robot_name>/<robot_name>.yaml`; what the robot is
stays in the descriptor, so nothing in the node assumes any one robot's layout.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

## Viewer layout

Rerun arranges entities by itself when nothing tells it otherwise, and camera
images that belong to a pinhole tend to land inside the 3D view instead of
getting panels of their own. The package ships a blueprint that lays out the
3D scene above the joint plots, which are grouped into tabs by limb with the
base velocity alongside them, next to one 2D view per camera. The
collision geometry is left out of the 3D view, since its boxes cover the mesh
they approximate:

```sh
$ rerun $(ros2 pkg prefix sobits_viz_rerun)/share/sobits_viz_rerun/config/sobit_home/sobit_home.rbl
```

The layout follows the robot descriptor: every camera stream gets a 2D view and
every joint group a plot tab, with the base velocity from `mobile_base`. The
`views` block of the robot's parameter file, e.g.
[config/sobit_home/sobit_home.yaml](config/sobit_home/sobit_home.yaml) for
SOBIT HOME, adjusts that without touching the descriptor: it renames a view,
turns one off, sets the frame the scene is resolved into, and for the joint
tabs merges groups (with their `uncommanded_joints`) and adds or excludes single joints. The node reads the
same block: a view that is off is not bridged either, and a camera's stream
settings live in its entry, so each camera is described in one place. A
camera, or a setting, left out gets the built-in defaults, shown here for
SOBIT HOME:

```yaml
views:
  scene: {name: "Scene", enable: true, show_collision: false,   # target_frame: odom_frame
          embed_urdf: true, tf_rate_limit_hz: 20.0}
  cameras:
    head_camera:                         # its depth view is "<name> depth"
      name: "Head"
      frustum_size_m: 0.3
      color: {use_compressed: true, history: false}
      depth:                             # also datatype, colormap
        enable: true
        rate_limit_hz: 30.0
        history: false                   # colormap_range_m: the descriptor's range_m
  joints:
    rate_limit_hz: 30.0
    tabs: ["arms", "hands"]              # the tabs shown; a group no tab lists is not plotted
    arms:
      name: "Arms"
      groups: ["arm_left", "arm_right"]
      position: true                     # the series this tab plots; more than
      velocity: true                     # one are stacked. Only what some tab
      effort: false                      # plots is logged
      command: true                      # the same series from the groups' command topics
    hands:
      name: "Hands"
      groups: ["hand_left", "hand_right"]
      add_joints: ["some_extra_joint"]   # beyond the groups and their uncommanded joints
      exclude_joints: ["hand_right_finger_c_ip_joint"]
  lidars:
    lidar_front: {enable: true, rate_limit_hz: 10.0, point_radius_m: 0.02, color: [255, 96, 96]}
  base: {name: "Base", enable: true, position: false, velocity: true, command: true}
```

Editing this file is enough; the next launch picks it up. To write a layout
without launching, for inspection or to hand to a viewer yourself:

```sh
$ python3 blueprint/make_blueprint.py --params config/sobit_home/sobit_home.yaml \
    --output /tmp/sobit_home.rbl
```

For another robot, point it at that robot's descriptor and parameter file. The
output name and the application id follow `app_id`, else the descriptor's `robot_id`:

```sh
$ python3 blueprint/make_blueprint.py --params /path/to/other_robot.yaml \
      --descriptor /path/to/other_robot.robot.yaml
```

<p align="right">(<a href="#readme-top">back to top</a>)</p>

## Notes

**Frame names.** On SOBIT HOME the real wrist cameras stamp their images with
frame ids like `sobit_home/hand_left_camera_optical_frame`, while the URDF
uses the bare `hand_left_camera_optical_frame`. The bridge strips the robot
name prefix from every frame id it sees so that both spellings land on the
same frame; SOBIT LIGHT's `sobit_light/` TF prefix is stripped the same way.
Set `enable_frame_prefix:=false` to turn that off, or `frame_prefix:=other/`
to strip something else.

**Depth units.** The robots publish depth as `16UC1` millimetres on the real
robot and in every simulator (`sim_depth_to_mm` converts the simulator's
`32FC1` metres, 0 outside the camera range). `32FC1` metres are still handled:
pixels beyond the far clip arrive as infinity and are logged as "no
measurement", otherwise they would stretch the viewer's depth range.

**Bandwidth.** Three raw colour streams at 30 Hz, as on SOBIT HOME, are
roughly 80 MB/s, and about 1.5 GB per minute in the viewer, which is why
`use_compressed` defaults to on. Set it to `false` if you need the unaltered
pixels.

**Colour lagging depth by seconds.** The SDK batches rows per entity and
sends an entity once its pending bytes reach `RERUN_FLUSH_NUM_BYTES`. At the
1 MiB default a depth frame ships within a few frames while ~4 KB JPEG rows
wait about ten seconds, and ~1 KB transform and joint rows arrive in lumps of
four to eight. The node sets `flush_num_bytes` (1000, below one row) before
opening the stream so every sample ships as logged; an already exported
`RERUN_FLUSH_NUM_BYTES` takes precedence for experiments.

**Sessions are not kept.** The viewer holds the session in memory only,
dropping the oldest data once its ceiling is reached and losing all of it when
the node exits. Streams logged with `history: false` are not even kept that
long: only their latest frame is in the viewer at any time.

**Missing covers on the model.** On SOBIT HOME, Rerun's COLLADA reader rejects
the five `.dae` meshes in `sobit_home_description` with `unexpected element
library_nodes`, so the cosmetic covers are absent while every `.stl` part
loads. Converting those meshes to STL is the workaround.

**Nothing shows up.** Check that the robot is publishing
(e.g. `ros2 topic hz /sobit_home/head_camera/color/image_raw`) and that the DDS
settings match; in the container that means
`export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. If the robot model is missing
but the images are fine, the node logs a warning naming the first mesh file it
could not find, which usually means the workspace was not sourced.

<p align="right">(<a href="#readme-top">back to top</a>)</p>
