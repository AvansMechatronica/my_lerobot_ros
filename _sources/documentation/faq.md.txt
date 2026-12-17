# Veel gestelde vragen

Hier vind je antwoorden op veel gestelde vragen over de Lerobot ROS Repository. Als je een vraag hebt die hier niet beantwoord wordt, neem dan gerust contact op of voeg de vraag toe aan deze lijst.

## De robot loopt achter of beweegt traag tijdens teleoperatie

Controleer eerst de besturingsmodus. Met `movegroup_servo_jog` haalt de robot
maximaal ca. 0,25 rad/s, omdat MoveIt Servo steeds vanaf de gemeten positie
rekent. Gebruik voor de Teachbot `direct_joint_position` (zie
[MoveGroup-besturingsmodi](movegroup_control_modes.md#direct-joint-position)).

Meet daarna waar de snelheid verloren gaat met het diagnosescript. Het luistert
alleen mee en stuurt niets naar de robot. Start het in een tweede terminal
terwijl je teleopereert en maak een paar snelle bewegingen met de Teachbot:

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/lerobot/my_lerobot_ros/scripts/diagnose_tracking.py --duration 20
```

Het script toont per joint (p95 / max):

| Kolom | Betekenis |
| --- | --- |
| `teach err` | Teachbot-doel (met offsets) min gemeten robotpositie. Alleen metingen met een fout kleiner dan 1 rad tellen mee. |
| `jog vel` | Snelheid die lerobot naar Servo stuurt (alleen in de Servo-modus). |
| `cmd vel` | Snelheid van de positiecommando's naar de robot. |
| `robot vel` | Gemeten snelheid van de robot. |
| `cmd lead` | Hoe ver het commando vóór de gemeten positie ligt. |

Zo lees je het resultaat:

- `cmd vel` zit op `direct_max_velocity` en `teach err` loopt op: de
  snelheidslimiet begrenst. Verhoog `direct_max_velocity` stap voor stap.
- `cmd vel` is hoog maar `robot vel` laag en `cmd lead` groot: de robot of de
  driver volgt niet (CPU-belasting, netwerk). Blijft `cmd lead` onder
  ca. 0,2 rad, dan is er ruimte tot de stopgrens `direct_max_tracking_error`.
- In de Servo-modus is `jog vel` hoog maar `cmd vel` laag: Servo begrenst.
- Gaten van meer dan 100 ms in de commando's: de teleoperatie-loop haperde.

Sluit ook overbodige RViz-vensters en GUI's: op de Jetson kost dat
merkbaar CPU-tijd, die de 125 Hz-regeling van de robot kan verstoren.

## De robot staat stil na het uitschakelen van de Teachbot

Dat is bedoeld. Zonder Teachbot-doel remt de robot af en blijft hij staan.
Schakel de Teachbot weer in (knop 1) zodra alle joints binnen
`joint_threshold` van de robot staan.