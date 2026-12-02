# Team 5: Network and machine setup

Last updated: 2026-11-04 by Alex
Fill every `<...>` below. Update this file whenever an address, username or setting changes.

**Do not write passwords, university logins or private SSH keys in this file.**
Defaults from the course guides are noted as "default, see guide".

---

## 0. Quick start: laptop Ethernet profile

Use this to set up a team laptop so a cable reaches **either the NUC or the arm Pi**. Both are on the arm network `10.3.14.0/24`, so one profile works for both. Once we have the Ethernet switch (section 2), the same profile reaches every machine plugged into it, the rover Pi included.

### Addresses already taken on `10.3.14.0/24`

| Address | Machine |
| --- | --- |
| `10.3.14.59` | Arm Pi |
| `10.3.14.60` | Alex's laptop |
| `10.3.14.61` | NUC |
| `10.3.14.62` | Yutong's laptop |

A new person takes the next free address (`10.3.14.63`, …) and adds it to this table and to section 3. Every machine needs its own address, even ones that are never plugged in at the same time.

### Commands (Ubuntu, cable plugged in)

```bash
nmcli dev status                         # find the Ethernet device name (e.g. enp0s31f6, eth0)
sudo nmcli con add type ethernet ifname <device> con-name robots-eth \
  ipv4.method manual \
  ipv4.addresses 10.3.14.<yours>/24 \
  ipv6.method disabled
sudo nmcli con up robots-eth
ip -4 addr show                          # Ethernet shows only 10.3.14.<yours>
```

- `manual`: there is no DHCP server on the cable, so the laptop sets its own address.
- No gateway, on purpose: internet traffic stays on Wi-Fi.
- Do **not** add a `10.0.0.x` address here. That subnet belongs to the rover Wi-Fi (see the rule in section 2).

If the profile already exists (for example, to change the address): `sudo nmcli con mod robots-eth ipv4.addresses 10.3.14.<yours>/24`, then `sudo nmcli con up robots-eth`.

### Test

```bash
ping 10.3.14.61 && ssh team5@10.3.14.61      # cable to the NUC
ping 10.3.14.59 && ssh elephant@10.3.14.59   # cable to the arm Pi
```

Then add the section 1 `~/.bashrc` block and open the firewall ports so ROS topics show up as well.

---

## 1. ROS settings (same on every machine)

| Setting | Value |
| --- | --- |
| `ROS_DOMAIN_ID` | `5` |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` |
| ROS distro | Jazzy (Ubuntu 24.04) |
| DDS UDP ports for Domain 5 (firewall) | `8650:8899` (= 7400 + 250 × 5, then +249) |

Block for every `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/leo_team_ws/install/setup.bash 2>/dev/null
export ROS_DOMAIN_ID=5
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

If `ufw` is active: `sudo ufw allow 8650:8899/udp`

---

## 2. Networks

| Network | Subnet | Carried over | Who is on it |
| --- | --- | --- | --- |
| Arm network | `10.3.14.0/24` | Ethernet | NUC, arm Pi, laptop (when wired) |
| Rover network | `10.0.0.0/24` | Rover Wi-Fi (`LeoRover-GROUP5`) | Rover Pi (the access point), NUC, laptop |
| Internet | | `eduroam` Wi-Fi | NUC and laptop, one at a time (one Wi-Fi radio each) |

Rule: **one path per network.** Never give two ports of one machine addresses in the same subnet.

### Now vs. once we have the Ethernet switch

| Link | Now | With the switch (planned) |
| --- | --- | --- |
| NUC ↔ arm Pi | Ethernet cable, direct | Ethernet, through the switch |
| NUC ↔ rover Pi | Rover Wi-Fi (NUC joins `LeoRover-GROUP5` as `10.0.0.3`) | Ethernet, through the switch. The rover Pi gets a `10.3.14.x` address on its Ethernet port |
| Laptop ↔ NUC / arm Pi | Cable into the NUC or the arm Pi (swap cables) | Any free switch port reaches every machine |
| Laptop ↔ rover Pi | Rover Wi-Fi | Either the rover Wi-Fi or a switch port |
| NUC internet | `eduroam`, but not while on the rover Wi-Fi | `eduroam` all the time, since the NUC no longer needs the rover Wi-Fi |

Why bother: Wi-Fi can drop packets, and the lab's radio space may be shared with other teams; a cable has neither problem.
The NUC has a single Ethernet port, so a switch is the only way to wire it to both Pis.
Nothing changes in the ROS settings (section 1): ROS 2 finds nodes the same way over either link.

When the switch arrives:
1. Pick a free `10.3.14.x` for the rover Pi and add it to the table in section 0 and to section 3.
2. Give the rover Pi's Ethernet port that address (static, no gateway). Leave its Wi-Fi hotspot running for laptops.
3. Remove the NUC's static `10.0.0.3` Wi-Fi setup (section 4.3) so it doesn't reach the rover over two paths.
4. Run the checks in section 6.

Rover's DHCP range (addresses it hands out): `<check: grep dhcp-range /etc/dnsmasq.conf on the rover Pi>`
Static addresses must be **outside** that range.

---

## 3. Machines and addresses

| Device | Hostname | Interface | Address | Profile name | Username | Set up by / date |
| --- | --- | --- | --- | --- | --- | --- |
| NUC | team5-NUC12WSK-B | Ethernet | `10.3.14.61/24` | Wired connection 1 | team5 | `<name, date>` |
| NUC | `<nuc-hostname>` | Wi-Fi | `10.0.0.3/24` | `LeoRover-GROUP5` | | `<name, date>` |
| Arm Pi (myCobot 280 Pi) | `<arm-hostname>` | Ethernet | `10.3.14.59/24` | netplan `50-cloud-init.yaml` | `elephant` | A3 |
| Rover Pi (Leo, LeoOS) | `leo` | Wi-Fi AP | `10.0.0.1` | hostapd | `pi` | R2, R3 |
| Rover Pi | `leo` | Ethernet | Not used yet. Planned: `10.3.14.<free>/24` once the switch arrives | | | `<date>` |
| Team laptop Alex | `alexUoM` | Ethernet | `10.3.14.60/24` | `robots-eth` | | Alex, 2026-12-02 |
| Team laptop Alex | `alexUoM` | Wi-Fi | DHCP | `eduroam` / `LeoRover-GROUP5` | | |
| Team laptop Yutong | `<laptop-hostname>` | Ethernet | `10.3.14.62/24` | `robots-eth` | | Yutong, `<date>` |
| Ethernet switch (planned, not here yet) | n/a | | | | | `<make/model, which ports, how it's powered>` |

Passwords are not kept in this repo. Rover Pi, arm Pi and rover Wi-Fi: default, see the LeoOS and myCobot guides. NUC: ask the team.

---

## 4. Setup commands

### 4.1 NUC: SSH server (once, with internet via eduroam)

```bash
sudo apt install openssh-server          # installs the SSH server program
sudo systemctl enable --now ssh          # start it now and at every boot
whoami; hostname                         # record these in section 3
```

### 4.2 NUC: Ethernet (arm network only)

```bash
nmcli con show                           # find the wired profile name; copy it into section 3
sudo nmcli con mod "<NUC wired profile>" \
  ipv4.method manual \
  ipv4.addresses "10.3.14.61/24" \
  ipv6.method disabled
sudo nmcli con up "<NUC wired profile>"
ip -4 addr show                          # check: Ethernet shows only 10.3.14.61
```

No gateway on purpose: internet traffic stays on Wi-Fi.

### 4.3 NUC: Wi-Fi to the rover (rover network, temporary until the switch arrives)

```bash
nmcli dev wifi connect "LeoRover-GROUP5" password "<rover wifi password>"   # first time only
sudo nmcli con mod "LeoRover-GROUP5" ipv4.method manual ipv4.addresses 10.0.0.3/24
sudo nmcli con up "LeoRover-GROUP5"
```

Warning: joining the rover's Wi-Fi drops `eduroam`. Do installs and `git pull` first.

### 4.4 Laptop: Ethernet (already set)

Profile `robots-eth`: manual, `10.3.14.60/24`, no gateway (set up with the section 0 quick start).

### 4.5 Connecting

| From | To | Command |
| --- | --- | --- |
| Laptop (cable) | NUC | `ssh <nuc-username>@10.3.14.61` |
| Laptop (on rover Wi-Fi) | NUC | `ssh <nuc-username>@10.0.0.3` |
| NUC | Arm Pi | `ssh elephant@10.3.14.59` |
| Laptop or NUC (on rover Wi-Fi) | Rover Pi | `ssh pi@10.0.0.1` |
| Anything on the switch (planned) | Rover Pi | `ssh pi@10.3.14.<rover>` |

---

## 5. Clock sync (task C5)

On the NUC, in `/etc/chrony/chrony.conf`:

```text
allow 10.0.0.0/24
allow 10.3.14.0/24
local stratum 10
```

On the arm Pi: `server 10.3.14.61 iburst`
On the rover Pi: `server 10.0.0.3 iburst`

---

## 6. Checks (tick when done, with date)

- [ ] `ping 10.3.14.61` works from the laptop (cable) `<date>`
- [ ] `ssh <nuc-username>@10.3.14.61` works `<date>`
- [ ] NUC reaches arm: `ping 10.3.14.59` and `ssh elephant@10.3.14.59` `<date>`
- [ ] NUC reaches rover: `ping 10.0.0.1` and `ssh pi@10.0.0.1` `<date>`
- [ ] Laptop on rover Wi-Fi reaches NUC: `ssh <nuc-username>@10.0.0.3` `<date>`
- [ ] `echo $ROS_DOMAIN_ID` prints `5` on every machine `<date>`
- [ ] talker/listener works between laptop and NUC `<date>`
- [ ] `ros2 topic list` on the NUC shows rover topics `<date>`
- [ ] `ros2 topic list` on the NUC shows arm topics (namespaced `/arm`) `<date>`
- [ ] No address appears twice in section 3 `<date>`
- [ ] Switch: NUC reaches the rover Pi over Ethernet (`ping 10.3.14.<rover>`), and `ros2 topic list` still shows rover topics with the NUC off the rover Wi-Fi `<date>`

---

## 7. Known issues and notes

| Date | Issue | Cause / fix | By |
| --- | --- | --- | --- |
| 2026-11-04 | `ros2 multicast send/receive` shows nothing over Ethernet, while talker/listener works | The tool sends out of the default-route port (Wi-Fi). Not a fault. Test with Wi-Fi off to confirm. | |
| `<date>` | `<issue>` | `<fix>` | `<name>` |

Open questions:
- When do we get the Ethernet switch, and where does it mount and get power on the robot?
- `<Does the Battery Power Box / power banks give the voltages we need (SE3)?>`
