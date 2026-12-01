# OSIR Crawler Dashboard

Plug the Logitech F310 and Ethernet into the operator laptop, switch the F310 to **X**, and power on the crawler. Open **OSIR Dashboard.cmd** on Windows, or run `bash docker/run-dashboard.sh` on Ubuntu. Once provisioned, the Windows launcher can be used from a desktop shortcut. Start with the sticks centred and the right bumper released, then press and hold the right bumper to drive.

The dashboard publishes ROS 2 `sensor_msgs/msg/Joy` on `/joy` from the operator laptop. On the crawler, `teleop_twist_joy` converts the input to `/cmd_teleop` and the command arbiter controls whether it reaches the motor controller. The dashboard stops sending active controller input when the controller disconnects. Use the crawler bring-up with `command_arbiter.require_joy=true` for manual operation so loss of joystick traffic disarms the crawler and prevents autonomous fallback. This image contains the two packages in this repository. The crawler hardware bring-up needs its own driver, controller, odometry and IMU packages.

## One-time setup for the operator laptop

### Windows

Copy the complete project to a permanent folder on the Windows laptop and double-click **Setup OSIR Dashboard.cmd**. Run it from the operator's Windows account. It will request administrator approval for Windows changes and ask for the crawler's Ethernet IPv4 address and ROS domain ID. If Windows asks for a reboot, run setup again afterward. A new Ubuntu installation will ask you to choose a Linux username and password.

Setup installs Ubuntu WSL2 if needed, enables mirrored networking, starts Docker automatically in Ubuntu, builds the image, adds DDS firewall rules scoped to the crawler's address and domain, and creates the **OSIR Dashboard** desktop shortcut. It can restart WSL while applying settings. The laptop still needs an Ethernet address on the crawler's subnet. If that link uses static addresses, use the address assigned for the laptop rather than the crawler's address. This setup uses Windows 11 22H2 or newer with WSLg. [WSLg setup](https://learn.microsoft.com/windows/wsl/tutorials/gui-apps) · [WSL networking](https://learn.microsoft.com/windows/wsl/networking)

### Ubuntu

From a Bash terminal in the project folder, run `bash docker/setup-dashboard.sh`. It will ask for sudo access, install Docker and Compose if needed, enable the Linux controller drivers, and build the image. Sign out and back in if setup adds your account to the Docker group. Set `ROS_DOMAIN_ID` in a `.env` file beside `compose.yaml` if the crawler uses a domain other than 0. Then start the dashboard with `bash docker/run-dashboard.sh` from an X11 or XWayland graphical session.

On Windows, leave only the intended XInput controller connected. The dashboard treats multiple XInput devices as ambiguous and waits for a single controller. On Ubuntu, the dashboard reports when the local controller is connected. Use the **Logitech F310 controller** card to check live sticks and the right bumper.

## Diagnostics and optional services

For monitoring with local controller input disabled, run `docker compose up dashboard`. To inspect ROS discovery from a second Bash terminal, run:

```bash
docker compose run --rm --no-deps dashboard ros2 topic info /joy -v
```

During operator use, run the EKF and planner on the crawler. The image also contains both nodes for standalone development and testing, where they can be enabled with `docker compose --profile state-estimation up`.

To move a built image between hosts with the same CPU architecture, use `docker save -o osir-crawler-humble.tar osir-crawler:humble` and `docker load -i osir-crawler-humble.tar`. Copy this checkout for the launchers and Compose files.
