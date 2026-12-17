# MoveGroup-besturingsmodi

Deze pagina beschrijft de MoveGroup-besturingsmodi voor de UR-robot en hoe je
de gewenste modus instelt.

## Actietype kiezen

Het actietype bepaalt hoe de UR-robot de commando's verwerkt. De standaardwaarde
in `UrROS2InterfaceConfig` is `direct_joint_position`. Selecteer een modus met de
commandline-optie `--robot.ros2_interface.action_type` of wijzig `action_type`
in `UrROS2InterfaceConfig` in
`lerobot-robot-ur/lerobot_robot_ur/config_ur.py`.

In LeLab kies je de modus per robotprofiel bij **UR control mode** in de
apparaatinstellingen (standaard **Direct Joint Position**). Deze keuze gaat vóór
de waarde in `config_ur.py`. Selecteer **Universal Robot (ROS 2)** en
**Teachbot (ROS 2)** bij de apparaatinstellingen. Deze combinatie is geschikt
voor de Direct Joint Position-, joint-position-, Servo Jog- en Follow Joint
Trajectory-modi. Start LeLab vanuit dezelfde virtuele omgeving waarin de ROS
integraties zijn geïnstalleerd.

| Waarde | Beschrijving | Status |
| --- | --- | --- |
| `direct_joint_position` | Stuurt begrensde joint-posities op 125 Hz direct naar de position-controller, zonder MoveIt Servo. | Standaard; snel (ca. 1,5 rad/s), maar **zonder collision checking**. |
| `movegroup_servo_jog` | MoveIt Servo met joint-jog-commando's. | Geschikt voor de Teachbot; met collision checking, maar maximaal ca. 0,25 rad/s. |
| `movegroup_servo_twist` | MoveIt Servo met lineaire en hoek-snelheden. | Vereist een teleoperator die twist-commando's levert. |
| `movegroup_follow_joint_trajectory` | Stuurt joint-trajecten naar de trajectory-controller. | Beschikbaar. |
| `joint_position` | Stuurt joint-posities naar de position-controller. | Beschikbaar. |
| `movegroup_servo_pose` | MoveIt Servo pose-commando's. | De UR-actieafhandeling is nog niet geïmplementeerd. |
| `cartesian_velocity` | Cartesian velocity-commando's. | Niet geïmplementeerd. |
| `none` | Selecteert geen ROS-control-backend. | Niet bruikbaar voor teleoperatie. |

## Virtuele omgeving activeren

Voer LeRobot- en LeLab-commando's uit vanuit de virtuele omgeving waarin LeLab
en de ROS-integraties zijn geïnstalleerd. In de installatievoorbeelden op deze
site is dat:

```bash
cd ~/lerobot
source .venv/bin/activate
```

## LeRobot of LeLab starten

Start eerst de ROS 2-drivers die bij de gekozen besturingsmodus horen in
afzonderlijke terminals. Zorg dat ROS 2 Jazzy en eventuele ROS-workspace
overlays in de omgeving van die terminals zijn gesourced. Activeer in de
terminal voor LeRobot of LeLab de virtuele omgeving zoals hierboven beschreven.

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
Start de teleoperatie met het commando uit de sectie van de gewenste
besturingsmodus. Bijvoorbeeld voor de standaardmodus Direct Joint Position:
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=direct_joint_position \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=30
```
Dit commando staat ook in `scripts/teleoperate.bash`. Geef bij teleoperatie
zonder dataset geen camera mee: het wachten op een camerabeeld kost tot
ca. 33 ms per cyclus.

:::

:::{tab-item} LeLab
Start LeLab:
```bash
lelab
```
Open de apparaatinstellingen en selecteer **Universal Robot (ROS 2)** als robot
en **Teachbot (ROS 2)** als teleoperator. Start daarna de teleoperatie vanuit de
interface. Kies de besturingsmodus vooraf bij **UR control mode** in het
robotprofiel. Als LeLab in een andere virtuele omgeving is geïnstalleerd,
activeer dan die omgeving in plaats van `~/lerobot/.venv`.
:::

::::
:::::

## Direct Joint Position

Direct Joint Position is de standaardmodus. Een timer op 125 Hz (de
controller-frequentie van een UR5 uit de CB-serie) beweegt een commando-positie
naar het laatste doel van de teleoperator, met een snelheids- en
versnellingsbegrenzing, en stuurt die rechtstreeks naar
`/forward_position_controller/commands`. MoveIt Servo wordt niet gebruikt.

:::{warning}
In deze modus is de **collision checking van MoveIt Servo niet actief**. De
robot wordt alleen beschermd door de snelheids-, versnellings- en
joint-limieten hieronder. Begin bij een nieuwe opstelling met een lage
snelheid, bijvoorbeeld `--robot.ros2_interface.direct_max_velocity=0.5`, en
houd de noodstop binnen bereik.
:::

Waarom niet via Servo? MoveIt Servo rekent elke cyclus opnieuw vanaf de
**gemeten** robotpositie. Zijn commando ligt daardoor nooit meer dan
maximale snelheid × `publish_period` (ca. 0,013 rad) vóór de robot. Met de
vertraging van de UR (ca. 50 ms) haalt de robot dan maximaal ca. 0,25 rad/s.
Direct Joint Position haalt ca. 1,5 rad/s.

Veiligheidsgedrag:

- De commando-positie start altijd vanaf de gemeten positie; bij inschakelen
  springt de robot niet.
- Komt er geen nieuw doel binnen (teleoperatie gestopt, Teachbot
  uitgeschakeld), dan remt de robot direct af met de maximale versnelling en
  blijft hij staan.
- Loopt de robot meer dan `direct_max_tracking_error` achter op het commando
  (bijvoorbeeld bij een protective stop), dan wordt gedurende
  `direct_fault_hold_time` de gemeten positie gecommandeerd en daarna opnieuw
  gesynchroniseerd. Zo springt de robot niet bij hervatten.

Instellingen in `UrROS2InterfaceConfig` (of als
`--robot.ros2_interface.<naam>=<waarde>`):

| Parameter | Standaard | Betekenis |
| --- | --- | --- |
| `direct_max_velocity` | 1.5 | Maximale joint-snelheid [rad/s] (UR5-hardware: ca. 3,14). |
| `direct_max_acceleration` | 8.0 | Maximale joint-versnelling [rad/s²]. |
| `direct_kp` | 20.0 | Versterking dicht bij het doel [1/s]; hoger volgt strakker, lager is soepeler. |
| `direct_control_rate_hz` | 125.0 | Frequentie van begrenzer en publisher; gelijk aan de `update_rate` van de controller manager. |
| `direct_stale_timeout` | 0.25 | Na zoveel seconden zonder nieuw doel remt de robot af en blijft staan. |
| `direct_max_tracking_error` | 0.25 | Maximale achterstand [rad] voordat de robot als "volgt niet" wordt gezien. |
| `direct_fault_hold_time` | 1.0 | Wachttijd [s] na zo'n fout voordat opnieuw gesynchroniseerd wordt. |

Gebruik `scripts/diagnose_tracking.py` om te zien of de snelheidslimiet of de
robot zelf de beperkende factor is (zie de [FAQ](faq.md)).

### Echte robot

Start de Teachbot:

```bash
ros2 launch teachbot_ros teachbot_rviz.launch.py
```

Start de UR-robot met de position-controller:

```bash
ros2 launch my_ur_bringup real_robot.launch.py initial_joint_controller:=forward_position_controller
```

MoveGroup en Servo zijn voor deze modus niet nodig. Ze mogen wel draaien:
Servo publiceert alleen als hij commando's ontvangt.

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=direct_joint_position \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=30
```
:::

:::{tab-item} LeLab
```bash
leLab
```
Start `leLab`, selecteer **Universal Robot (ROS 2)** en **Teachbot (ROS 2)**,
kies bij **UR control mode** de optie **Direct Joint Position** en start de
teleoperatie in de interface.
:::

::::
:::::

### Simulatie

Start de Teachbot-simulatie:

```bash
ros2 launch teachbot_ros sim_teachbot_rviz.launch.py
```

Start de UR-simulatie met de position-controller:

```bash
ros2 launch my_ur_bringup simulation.launch.py initial_joint_controller:=forward_position_controller
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=direct_joint_position \
  --robot.ros2_interface.sim=true \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=30
```
:::

:::{tab-item} LeLab
Start `leLab`, selecteer **Universal Robot (ROS 2)** en **Teachbot (ROS 2)**,
kies bij **UR control mode** de optie **Direct Joint Position** en start de
teleoperatie in de interface.
:::

::::
:::::

## MoveGroup Servo Jog

Servo Jog stuurt joint-jog-commando's naar MoveIt Servo. Deze modus is
geschikt voor de Teachbot en behoudt de collision checking van Servo, maar de
robot haalt maximaal ca. 0,25 rad/s (zie [Direct Joint Position](#direct-joint-position)
voor de oorzaak). De jog-snelheid wordt berekend als
`jog_kp × (doel − gemeten) + doelsnelheid`; met `jog_kp` (standaard 10) en
`jog_feedforward` (standaard aan) stel je dit bij. Houd de teleoperatie op
ca. 30 fps: bij 10 fps loopt de `incoming_command_timeout` (0,1 s) van Servo
af en stopt de robot steeds even.

### Echte robot

Start de Teachbot:

```bash
ros2 launch teachbot_ros teachbot_rviz.launch.py
```

Start de UR-robot:

```bash
ros2 launch my_ur_bringup real_robot.launch.py initial_joint_controller:=forward_position_controller
```

Start MoveGroup met Servo:

```bash
ros2 launch my_ur_bringup movegroup.launch.py launch_servo:=true
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=movegroup_servo_jog \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=30
```
:::

:::{tab-item} LeLab
```bash
leLab
```

Start `leLab`, selecteer **Universal Robot (ROS 2)** en **Teachbot (ROS 2)**
en start de teleoperatie in de interface. Kies vooraf de juiste modus bij
**UR control mode** in het robotprofiel.
:::

::::
:::::

### Simulatie

Start de Teachbot-simulatie:

```bash
ros2 launch teachbot_ros sim_teachbot_rviz.launch.py
```

Start de UR-simulatie met MoveGroup Servo:

```bash
ros2 launch my_ur_bringup simulation.launch.py initial_joint_controller:=forward_position_controller launch_servo:=true
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=movegroup_servo_jog \
  --robot.ros2_interface.sim=true \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=30
```
:::

:::{tab-item} LeLab
```bash
leLab
```
Start `leLab`, selecteer **Universal Robot (ROS 2)** en **Teachbot (ROS 2)**
en start de teleoperatie in de interface. Kies vooraf de juiste modus bij
**UR control mode** in het robotprofiel.
:::

::::
:::::

## MoveGroup Servo Twist

Servo Twist stuurt de robot aan met lineaire en hoek-snelheden. Gebruik een
teleoperator die twist-commando's levert, zoals `gamepad_6dof`. De
Teachbot-teleoperator levert joint-posities en is niet compatibel met deze
modus. LeLab's ingebouwde keyboard- en gamepad-teleoperators leveren
joint-jogcommando's, geen twist-commando's; gebruik hiervoor LeRobot met een
compatibele twist-teleoperator.

Verbind de fysieke controller (bijvoorbeeld via Bluetooth) met de computer
voordat je teleoperatie start.

### Echte robot

Start de UR-robot:

```bash
ros2 launch my_ur_bringup real_robot.launch.py initial_joint_controller:=forward_position_controller
```

Start MoveGroup met Servo:

```bash
ros2 launch my_ur_bringup movegroup.launch.py launch_servo:=true
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=movegroup_servo_twist \
  --teleop.type=gamepad_6dof \
  --fps=15
```
:::

:::{tab-item} LeLab
```bash
leLab
```
:::

::::
:::::

### Simulatie

Start de UR-simulatie met MoveGroup Servo:

```bash
ros2 launch my_ur_bringup simulation.launch.py initial_joint_controller:=forward_position_controller launch_servo:=true
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=movegroup_servo_twist \
  --teleop.type=gamepad_6dof \
  --fps=15
```
:::

:::{tab-item} LeLab
```bash
leLab
```

:::

::::
:::::

## MoveGroup Follow Joint Trajectory

Deze modus stuurt joint-trajecten naar de trajectory-controller. Gebruik de
Teachbot-teleoperator om de UR-robot te bedienen.

### Echte robot

Start de Teachbot:

```bash
ros2 launch teachbot_ros teachbot_rviz.launch.py
```

Start de UR-robot:

```bash
ros2 launch my_ur_bringup real_robot.launch.py
```

Start MoveGroup:

```bash
ros2 launch my_ur_bringup move_group.launch.py
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=movegroup_follow_joint_trajectory \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=15
```
:::

:::{tab-item} LeLab
Start `leLab`, selecteer **Universal Robot (ROS 2)** en **Teachbot (ROS 2)**
en start de teleoperatie in de interface. Kies vooraf de juiste modus bij
**UR control mode** in het robotprofiel.
:::

::::
:::::

### Simulatie

Start de Teachbot-simulatie:

```bash
ros2 launch teachbot_ros sim_teachbot_rviz.launch.py
```

Start de UR-simulatie:

```bash
ros2 launch my_ur_bringup simulation.launch.py
```

Start de teleoperatie:

:::::{card}
::::{tab-set}

:::{tab-item} LeRobot
```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --robot.ros2_interface.action_type=movegroup_follow_joint_trajectory \
  --robot.ros2_interface.sim=true \
  --teleop.type=lerobot_teleoperator_teachbot \
  --fps=15
```
:::

:::{tab-item} LeLab
Start `leLab`, selecteer **Universal Robot (ROS 2)** en **Teachbot (ROS 2)**
en start de teleoperatie in de interface. Kies vooraf de juiste modus bij
**UR control mode** in het robotprofiel.
:::

::::
:::::

## MoveGroup Servo Pose

Servo Pose is niet geïmplementeerd in de UR-actieafhandeling. De huidige
teleoperatiecommando's sturen geen pose-commando's aan; selecteer deze modus
daarom niet voor teleoperatie.
