# ikart_hardware_interface

Questo pacchetto C++ implementa un'interfaccia hardware personalizzata (`hardware_interface::SystemInterface`) basata su **ros2_control** per rimpiazzare lo stack legacy YARP Robot Interface del robot mobile **iKart**. 

Utilizza l'interfaccia nativa Linux **SocketCAN** per comunicare direttamente a 1Mbit/s con i controller dei motori brushless dell'iKart (basati sull'architettura elettronica di iCub).

---

## Caratteristiche Principali
* **Integrazione ROS 2 Control**: Fornisce interfacce di stato (posizione, velocità) e interfacce di comando (velocità) ideali per il plug-in standard del controller `diff_drive_controller`.
* **SocketCAN Nativo**: Utilizza comunicazioni socket sincrone ed asincrone di Linux ad alta velocità senza richiedere librerie CAN di terze parti o l'overhead di YARP ed iCub middleware.
* **Controllo ad Anello Chiuso**: Esegue il parsing dei messaggi CAN periodici (`CLASS_PERIODIC`) per convertire i passi dell'encoder (ticks) in radianti e calcolare posizioni/velocità reali, pubblicate su `/joint_states`.
* **Sincronizzazione e Thread-Safety**: Thread dedicato per l'ascolto asincrono dei frame su `can0` protetto da meccanismi di mutua esclusione (`std::mutex`).

---

## Configurazione del Bus CAN

Prima di avviare l'hardware interface, assicurarsi che sul PC di bordo l'interfaccia CAN sia attiva alla velocità di **1 Mbit/s (1000000 bps)**.

Puoi abilitarla temporaneamente con:
```bash
sudo ip link set can0 up type can bitrate 1000000
```

Se vuoi renderla persistente su Ubuntu/macOS virtuale, assicurati che la configurazione di rete configuri ad esempio `/etc/network/interfaces` come riportato nel file locale `rc.local`.

---

## Struttura del Workspace e Compilazione

Questo pacchetto fa parte di un workspace colcon ROS 2 standard.

1. Spostarsi nel workspace e clonare o copiare questo pacchetto in `src/`:
   ```bash
   cd /usr/local/src/robot/iCart/
   # Assicurarsi che i sorgenti siano organizzati
   ```

2. Eseguire il source dell'ambiente di ROS 2 (Desktop o Base):
   ```bash
   source /opt/ros/humble/setup.zsh # O bash a seconda della shell
   ```

3. Risolvere le dipendenze ed eseguire la compilazione:
   ```bash
   colcon build --symlink-install --packages-select ikart_hardware_interface
   ```

4. Eseguire il sorgente del pacchetto installato:
   ```bash
   source install/setup.zsh
   ```

---

## Configurazione e Parametri

I parametri hardware di controllo sono posizionati all'interno della definizione `<ros2_control>` del file URDF:
* **`can_interface`**: Nome del socket CAN Linux (tipicamente `can0`).
* **`left_wheel_motor_id`**: ID CAN del motore sinistro (default: `1`).
* **`right_wheel_motor_id`**: ID CAN del motore destro (default: `2`).
* **`encoder_cpr`**: Risoluzione dell'encoder integrato (default: `4096.0`).
* **`gear_ratio`**: Rapporto di riduzione della ruota (es. `15.0`).
* **`wheel_diameter`**: Diametro delle ruote in metri (default: `0.2`m).

Tali parametri possono essere personalizzati all'interno di:
`urdf/ikart.urdf.xacro`

Le proprietà cinematiche del robot (carreggiata, limiti di velocità/accelerazione, rate dei controller) per il controller di guida differenziale sono definite in:
`config/ikart_controllers.yaml`

---

## Esecuzione

Per avviare l'interfaccia hardware dell'iKart congiuntamente al caricatore dei controller `ros2_control`:

```bash
ros2 launch ikart_hardware_interface ikart.launch.py
```

Questo comando andrà ad eseguire:
1. `robot_state_publisher` per ricostruire l'albero delle trasformazioni geometriche (TF).
2. Il modulo principale `ros2_control_node` caricando l'interfaccia `ikart_hardware_interface/IKartSystemHardware`.
3. Lo spawner di `joint_state_broadcaster` (lettura correnti, velocità e posizioni).
4. Lo spawner di `ikart_base_controller` (`diff_drive_controller`) per accettare comandi di velocità su `/ikart_base_controller/cmd_vel_unstamped` o `/cmd_vel` ed effettuare l'odometria.

### Test dei Comandi

Con le regole di rimappatura integrate in [launch/ikart.launch.py](launch/ikart.launch.py), il topic di comando principale è esposto direttamente sul canale globale standard `/cmd_vel` (mentre la telemetria odométrica è esposta su `/odom`).

Per far muovere il robot in avanti a $0.2 \text{ m/s}$:
```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

---

## Navigazione Autonoma con Navigation2 (Nav2)

Questo pacchetto integra il supporto completo per la navigazione autonoma standard ROS 2 seguendo la specifica **REP-105**.

### 1. Albero dei Frame di Trasformazione (TF)
L'architettura delle trasformazioni geometriche è strutturata per la localizzazione ad anello chiuso:
```mermaid
graph TD
    map[map] -->|AMCL / SLAM| odom[odom]
    odom -->|diff_drive_controller| base_footprint[base_footprint]
    base_footprint -->|robot_state_publisher| base_link[base_link]
    base_link -->|Giunto Fisso| laser_frame[laser_frame]
    base_link -->|Giunto Fisso| imu_link[imu_link]
```

* **`odom` -> `base_footprint`**: Questa trasformazione dinamica è costantemente pubblicata su `/tf` dal `diff_drive_controller` dell'iKart, combinando i feedback degli encoder SocketCAN convertiti in tempo reale.
* **`base_footprint` -> `base_link`**: Corrisponde alla proiezione geometrica del robot al suolo (altezza dell'asse ruote ~ 0.1m). È pubblicata staticamente da `robot_state_publisher` interpretando l'URDF del file [urdf/ikart.urdf.xacro](urdf/ikart.urdf.xacro).
* **`base_link` -> `laser_frame` / `imu_link`**: Fornisce le coordinate fisse del LIDAR e dell'unità IMU utili per i calcoli di obstacle avoidance e di orientamento di Nav2.

### 2. Installazione di Navigation2
Assicurati di aver installato i pacchetti Nav2 corrispondenti alla tua distribuzione ROS 2 (es. Humble):
```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
```

### 3. File di Configurazione di Nav2
Il file [config/nav2_params.yaml](config/nav2_params.yaml) è configurato specificamente per le dimensioni fisiche e cinematiche dell'iKart:
* Definisce l'ingombro del robot (`robot_radius: 0.35` metri).
* Imposta i sensori di osservazione dei costmap puntando sul canale `/scan`.
* Configura i controller locali ad alte prestazioni (come `RotationShimController` accoppiato a `DWBLocalPlanner`) per raddrizzare il robot prima di percorrere traiettorie lunghe, massimizzando l'efficacia della navigazione in ambienti stretti.

### 4. Avvio della Navigazione

1. Avviare inizialmente lo stack hardware dell'iKart (abilitando i motori in SocketCAN e attivando l'odometria):
   ```bash
   ros2 launch ikart_hardware_interface ikart.launch.py
   ```

2. *(Opzionale)* Avviare il proprio nodo driver del LIDAR reale che pubblichi i dati sul topic globale `/scan` (ad esempio con un laser Hokuyo, SICK o RPLidar).

3. Caricare lo stack di navigazione di Nav2 fornendo la mappa dell'ambiente:
   ```bash
   ros2 launch ikart_hardware_interface navigation.launch.py map:=/percorso/della/tua/mappa.yaml
   ```

4. Aprire RViz2 per monitorare e lanciare i target di navigazione:
   ```bash
   rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz
   ```
   Usa il pulsante **"2D Pose Estimate"** in RViz per inizializzare la posa del robot sulla mappa, e successivamente **"Nav2 Goal"** per indicare la destinazione autonoma desiderata.

