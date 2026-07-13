#openarm_uros

# OpenArm Button-Triggered Pose Bridge

A minimal pipeline that lets a physical button on an STM32 NUCLEO-F401RE trigger the
OpenArm bimanual robot (in RViz2 + MoveIt2) to move to a pre-defined pose. The button
event travels from the MCU to ROS 2 via **micro-ROS**, and a small bridge node
translates that event into joint trajectory commands, reusing the direct
`FollowJointTrajectory` action-client pattern from an earlier gesture-control project.

```
[NUCLEO-F401RE]                                    [Laptop]
 GPIO button poll (StartDefaultTask)
        |
 debounce + rising-edge detect
        |
 micro-ROS publisher: std_msgs/Bool on "/button_event"
        |
   (USB CDC serial, micro-ROS transport)
        |
        v
 micro_ros_agent (serial mode) ---exposes---> /button_event (real ROS 2 topic)
                                                      |
                                                      v
                                        openarm_button_bridge node
                                        - toggles home/target pose
                                        - sends FollowJointTrajectory
                                          goals to controllers
                                                      |
                                                      v
                                     MoveIt2 controller_manager + RViz2
```

## Table of contents

1. [Hardware & software requirements](#1-hardware--software-requirements)
2. [Part A — STM32 firmware (CubeMX + micro-ROS)](#part-a--stm32-firmware-cubemx--micro-ros)
3. [Part B — Build & flash the firmware](#part-b--build--flash-the-firmware)
4. [Part C — micro-ROS agent](#part-c--micro-ros-agent)
5. [Part D — ROS 2 bridge package](#part-d--ros-2-bridge-package)
6. [Part E — Running the full pipeline](#part-e--running-the-full-pipeline)
7. [Part F — Testing & verification](#part-f--testing--verification)
8. [Troubleshooting](#troubleshooting)
9. [Credits](#credits)

---

## 1. Hardware & software requirements

**Hardware**
- NUCLEO-F401RE board (onboard ST-LINK, no separate programmer needed)
- USB cable (MCU ↔ laptop)
- Laptop running Ubuntu with ROS 2 (this guide assumes the same distro your
  OpenArm/MoveIt2 stack already targets)

**Software**
- STM32CubeMX
- `arm-none-eabi-gcc` toolchain (bare-metal, **not** the `arm-none-linux-gnueabihf` variant)
- `make`
- `openocd`
- Docker (only needed once, to build the micro-ROS static library)
- ROS 2 (Humble or whichever distro your OpenArm workspace uses) + `colcon`
- Your existing OpenArm + MoveIt2 + RViz2 workspace

---

## Part A — STM32 firmware (CubeMX + micro-ROS)

This follows [lFatality's micro-ROS STM32 tutorial](https://github.com/lFatality/stm32_micro_ros_setup),
with the button-specific changes called out where they diverge.

### A.1 Create the CubeMX project

1. Create a new CubeMX project for the NUCLEO-F401RE.
2. `System Core → RCC → High Speed Clock (HSE)` → **Crystal/Ceramic Resonator**
3. `System Core → SYS → Timebase Source` → **TIM1**
4. `Middleware → FREERTOS → Interface` → **CMSIS_V2**
   - `Configuration → Task and Queues` → double-click `defaultTask` → set **stack size to 3000** (words; must exceed 10,000 bytes — 3000 × 4 = 12,000 bytes).
5. `Connectivity` → enable the UART/USART you'll use for the micro-ROS transport (typically the ST-LINK virtual COM port UART).
   - `DMA Settings` → **Add** → select both **Rx** and **Tx**.
   - Rx DMA → **Mode: Circular**.
   - Priority → **Very High** for both Rx and Tx.
   - `NVIC Settings` → enable the **UARTx global interrupt**.
6. Set up `Clock Configuration` for the F401RE.
7. `Project Manager`:
   - Pick your project folder.
   - `Toolchain / IDE` → **Makefile**.
   - Optional: `Code Generator` → generate a `.c/.h` pair per peripheral.
8. **Generate Code.**

### A.2 Pull in the micro-ROS utils

From the root of the generated project:
```bash
git clone https://github.com/micro-ROS/micro_ros_stm32cubemx_utils.git
```
Check out the branch matching your ROS 2 distro.

### A.3 Patch the Makefile

Append this after the "build the application" section of the CubeMX-generated `Makefile`:
```make
#######################################
# micro-ROS addons
#######################################
LDFLAGS += micro_ros_stm32cubemx_utils/microros_static_library/libmicroros/libmicroros.a
C_INCLUDES += -Imicro_ros_stm32cubemx_utils/microros_static_library/libmicroros/microros_include

C_SOURCES += micro_ros_stm32cubemx_utils/extra_sources/custom_memory_manager.c
C_SOURCES += micro_ros_stm32cubemx_utils/extra_sources/microros_allocators.c
C_SOURCES += micro_ros_stm32cubemx_utils/extra_sources/microros_time.c
C_SOURCES += micro_ros_stm32cubemx_utils/extra_sources/microros_transports/dma_transport.c

print_cflags:
	@echo $(CFLAGS)
```
> Watch for tabs vs. spaces — Makefiles require actual tab characters before commands.

### A.4 Build the micro-ROS static library (Docker, one-time)

From the project root:
```bash
docker pull microros/micro_ros_static_library_builder:<your_ros_distro>
docker run -it --rm -v $(pwd):/project \
  --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library \
  microros/micro_ros_static_library_builder:<your_ros_distro>
```
Confirm it detects non-empty `CFLAGS` during the process. If you hit
`'rcutils' exports library 'dl' which couldn't be found` — that's expected, ignore it.

### A.5 Add micro-ROS includes and button logic to the firmware

In `Core/Src/freertos.c` (or `main.cpp`, depending on your CubeMX generation settings):

**Includes:**
```c
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>
```

**Global state (button publisher + debounce):**
```c
rcl_publisher_t button_publisher;
std_msgs__msg__Bool button_msg;

static GPIO_PinState last_button_state = GPIO_PIN_SET;   // released, active-low
static uint32_t last_debounce_tick = 0;
#define DEBOUNCE_MS 50U
```
> The Nucleo's onboard **B1** user button is active-LOW (pressed = `GPIO_PIN_RESET`).
> Check `main.h` for the exact `B1_Pin` / `B1_GPIO_Port` defines CubeMX generated.

**`StartDefaultTask()`:**
```c
void StartDefaultTask(void *argument)
{
  rmw_uros_set_custom_transport(
    true,
    (void *) &huart2,               // match the UART you configured in A.1 step 5
    cubemx_transport_open,
    cubemx_transport_close,
    cubemx_transport_write,
    cubemx_transport_read);

  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
  freeRTOS_allocator.allocate = microros_allocate;
  freeRTOS_allocator.deallocate = microros_deallocate;
  freeRTOS_allocator.reallocate = microros_reallocate;
  freeRTOS_allocator.zero_allocate = microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
    printf("Error on default allocators (line %d)\n", __LINE__);
  }

  rclc_support_t support;
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rcl_node_t node;

  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "openarm_button_node", "", &support);

  rclc_publisher_init_default(
    &button_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "button_event");

  std_msgs__msg__Bool__init(&button_msg);
  button_msg.data = false;

  for (;;)
  {
    GPIO_PinState current_state = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
    uint32_t now = HAL_GetTick();

    if (current_state == GPIO_PIN_RESET &&           // pressed
        last_button_state == GPIO_PIN_SET &&          // was released
        (now - last_debounce_tick) > DEBOUNCE_MS)
    {
      button_msg.data = true;
      rcl_publish(&button_publisher, &button_msg, NULL);
      last_debounce_tick = now;
    }

    last_button_state = current_state;
    osDelay(10);   // 100 Hz poll
  }
}
```

### A.6 Add `syscalls.c` if the build complains about missing syscalls

If you get `undefined reference to _kill` / `_getpid` etc., add a `syscalls.c`
(see [lFatality's example](https://github.com/lFatality/stm32_micro_ros_setup#example-syscallsc))
to the project and add it to `C_SOURCES` in the Makefile.

---

## Part B — Build & flash the firmware

### B.1 Check/install prerequisites

```bash
arm-none-eabi-gcc --version
make --version
openocd --version
```

Install anything missing:
```bash
# make
sudo apt install make

# ARM bare-metal toolchain (get the current release URL from
# https://developer.arm.com/.../gnu-toolchain/gnu-rm/downloads — pick the
# "arm-none-eabi" bare-metal package, NOT arm-none-linux-gnueabihf)
cd ~/Downloads
wget <arm-gnu-toolchain-XX.X.relX-x86_64-arm-none-eabi.tar.xz link>
tar -xf arm-gnu-toolchain-*-arm-none-eabi.tar.xz
sudo mv arm-gnu-toolchain-*-arm-none-eabi /opt/
echo 'export PATH=$PATH:/opt/arm-gnu-toolchain-*-arm-none-eabi/bin' >> ~/.bashrc
source ~/.bashrc

# openocd
sudo apt install openocd
```

### B.2 Build

From the project root (where the patched `Makefile` lives):
```bash
make -j$(nproc)
```
Produces a `build/your_project_name.elf` on success.

### B.3 Flash

Plug in the Nucleo via USB, then:
```bash
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
  -c "program build/your_project_name.elf verify reset exit"
```
Expected tail of output:
```
** Programming Started **
** Programming Finished **
** Verify Started **
** Verify OK **
** Resetting Target **
```

**If `openocd` hangs or errors about "free":** unplug/replug the board's USB cable and retry.

**If the ST-LINK isn't found:** check `lsusb`, and if it's there but permission-denied, add a udev rule:
```bash
sudo tee /etc/udev/rules.d/49-stlink.rules > /dev/null <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="0483", ATTR{idProduct}=="374b", MODE="0666", GROUP="plugdev"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### B.4 Rebuild-and-flash one-liner (for iterating)

```bash
make -j$(nproc) && openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
  -c "program build/your_project_name.elf verify reset exit"
```

---

## Part C — micro-ROS agent

### C.1 Build the agent workspace (one-time)

```bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
source /opt/ros/$ROS_DISTRO/setup.bash
git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep update && rosdep install --from-path src --ignore-src -y
colcon build
source install/local_setup.bash

ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.sh
```

### C.2 Run the agent

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```
(Match `--dev` and `-b` to your actual port/baud — check `dmesg | grep tty` after
plugging in the board if `/dev/ttyACM0` isn't right.)

Expected log once the MCU connects:
```
[...] info | TermiosAgentLinux.cpp | init | running... | fd: 3
[...] info | Root.cpp | create_client | create | client_key: ...
[...] info | SessionManager.hpp | establish_session | session established | ...
[...] info | ProxyClient.cpp | create_participant | participant created | ...
[...] info | ProxyClient.cpp | create_topic | topic created | ...
[...] info | ProxyClient.cpp | create_publisher | publisher created | ...
[...] info | ProxyClient.cpp | create_datawriter | datawriter created | ...
```
If instead you see repeated `Serial port not found` — wrong device path, or the MCU isn't connected/flashed correctly.

---

## Part D — ROS 2 bridge package

### D.1 Create the workspace (skip if reusing your existing OpenArm workspace)

```bash
mkdir -p ~/openarm_ws/src
cd ~/openarm_ws/src
```

### D.2 Generate the package

```bash
ros2 pkg create --build-type ament_python --node-name button_bridge_node openarm_button_bridge
```

### D.3 Add the node code

Place `button_bridge_node.py` at:
```
~/openarm_ws/src/openarm_button_bridge/openarm_button_bridge/button_bridge_node.py
```

The node:
- Subscribes to `/button_event` (`std_msgs/Bool`), exposed by the micro-ROS agent.
- On each press, toggles between a HOME pose and a pre-defined TARGET pose.
- Sends goals directly to `/right_joint_trajectory_controller` and
  `/left_joint_trajectory_controller` via `FollowJointTrajectory` action clients
  (same pattern as the earlier gesture-control node — no MoveIt planning/collision
  checking in this path).
- Edit `get_pose()` inside the file to set your actual TARGET joint angles (degrees).

### D.4 Declare dependencies in `package.xml`

```xml
<depend>rclpy</depend>
<depend>std_msgs</depend>
<depend>control_msgs</depend>
<depend>trajectory_msgs</depend>
```

### D.5 Confirm `setup.py` entry point

```python
entry_points={
    'console_scripts': [
        'button_bridge_node = openarm_button_bridge.button_bridge_node:main',
    ],
},
```

### D.6 Build

```bash
cd ~/openarm_ws
colcon build --packages-select openarm_button_bridge --symlink-install
source install/setup.bash
```

`--symlink-install` lets you edit `button_bridge_node.py` (e.g. tweak pose values)
without rebuilding.

---

## Part E — Running the full pipeline

Open four terminals:

**Terminal 1 — OpenArm + MoveIt2 + RViz2** (your existing launch):
```bash
ros2 launch <your_openarm_bringup_package> <your_launch_file>.launch.py
```

**Terminal 2 — micro-ROS agent:**
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```

**Terminal 3 — bridge node:**
```bash
source ~/openarm_ws/install/setup.bash
ros2 run openarm_button_bridge button_bridge_node
```
Wait for:
```
[INFO] [button_bridge_node]: Action servers ready.
[INFO] [button_bridge_node]: Listening for button presses on /button_event
```

**Terminal 4 — free for `ros2 topic echo` / debugging** (see Part F).

Press the physical button on the Nucleo board — the arm should move to the TARGET
pose in RViz, then back to HOME on the next press.

---

## Part F — Testing & verification

Test incrementally rather than all at once — each layer below should work before
moving to the next.

### F.1 Firmware alone (no ROS bridge yet)

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```
In another terminal:
```bash
ros2 topic list        # confirm /button_event appears
ros2 topic echo /button_event
```
Press the button — expect one `data: true` per press, no duplicate/bounced messages.

### F.2 Bridge node in isolation (no button yet)

With the agent and bridge node running, manually publish a fake press to confirm the
action-client wiring and pose logic work before trusting the physical button:
```bash
ros2 topic pub --once /button_event std_msgs/msg/Bool "{data: true}"
```
Watch the bridge node's log and RViz for the expected motion.

### F.3 Full loop

Press the physical button and confirm:
- Bridge log shows `Button pressed → moving to TARGET pose` / `HOME pose`.
- RViz shows the arm moving accordingly.
- A press while `busy` (mid-motion) is logged as ignored, not queued/stacked.

### F.4 Sanity checks if nothing happens

```bash
ros2 node list           # confirm button_bridge_node and micro_ros agent's node are up
ros2 topic info /button_event   # confirm a publisher AND subscriber are both connected
ros2 action list         # confirm /right_joint_trajectory_controller/follow_joint_trajectory
                          # and the left-arm equivalent are present
```

---

## Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `openocd` hangs / errors about "free" | Unplug and replug the Nucleo's USB cable. |
| `undefined reference to _kill` / `_getpid` | Add `syscalls.c` to the project and `C_SOURCES`. |
| Program hangs at `rclc_support_init` | Wrong UART passed to `rmw_uros_set_custom_transport`, or just slow (~10s) — this is more common when testing without the agent already running. |
| Agent shows `Serial port not found` | Wrong `--dev` path, or MCU not flashed/connected. |
| Agent connects but no topic/participant appears | Another program (e.g. `screen`, `putty`) has the serial port open — close it. Also check GND is common if using a raw UART wire (not needed over USB CDC). |
| `/button_event` never fires | Check button GPIO polarity (`GPIO_PIN_RESET` vs `GPIO_PIN_SET`) matches your wiring — see note in A.5. |
| Bridge node "busy" forever | A previous trajectory goal never completed — check the action servers are actually running (`ros2 action list`) and that MoveIt's controllers are active. |
| Arm doesn't reach the pose you set | `get_pose()` values are in **degrees**, converted internally via `deg_list_to_rad()` — confirm you didn't paste radians by mistake. |

---

## Credits

- STM32 micro-ROS setup steps adapted from
  [lFatality/stm32_micro_ros_setup](https://github.com/lFatality/stm32_micro_ros_setup).
- Trajectory-sending pattern (`send_trajectory`, `deg_list_to_rad`, action-client
  structure) carried over from an earlier gesture-control ROS 2 node for the same
  OpenArm platform.
