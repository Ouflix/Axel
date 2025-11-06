# PID Controller pentru Robot

O implementare completă și flexibilă a unui controller PID (Proportional-Integral-Derivative) optimizată pentru aplicații robotice în Python.

## Caracteristici

- **Controller PID complet** cu toate cele trei componente (P, I, D)
- **Anti-windup** pentru prevenirea saturării integralului
- **Output limiting** pentru protecția hardware-ului
- **Sample time configurabil** pentru control periodic
- **Clase specializate** pentru control motoare
- **Documentație completă** și exemple practice

## Instalare

Copiază fișierele `pid_controller.py` în proiectul tău Python:

```bash
# Clone repository
git clone <repository-url>

# Sau copiază doar fișierul necesar
cp pid_controller.py your_project/
```

## Utilizare Rapidă

### Controller PID Simplu

```python
from pid_controller import PIDController

# Creează controller
pid = PIDController(
    kp=1.0,      # Gain proportional
    ki=0.1,      # Gain integral
    kd=0.05,     # Gain derivativ
    setpoint=100 # Valoare țintă
)

# Într-un loop de control
while True:
    current_value = read_sensor()
    control_output = pid.update(current_value, dt=0.01)
    apply_control(control_output)
```

### Controller pentru Motoare Robot

```python
from pid_controller import RobotMotorPID

# Creează controller pentru motor
motor_pid = RobotMotorPID(
    kp=1.5,
    ki=0.2,
    kd=0.1,
    max_speed=100
)

# Control viteză motor
target_speed = 50
current_speed = read_encoder()
motor_power = motor_pid.compute_motor_speed(target_speed, current_speed)
set_motor_power(motor_power)
```

## Exemple de Aplicații

### 1. Line Following (Robot care urmează linie)

```python
pid = PIDController(
    kp=1.5,
    ki=0.1,
    kd=0.05,
    setpoint=0,  # Centru linie
    output_limits=(-100, 100)
)

# În loop
sensor_value = read_line_sensor()  # Deviație de la centru
steering = pid.update(sensor_value)
set_motor_speeds(base_speed - steering, base_speed + steering)
```

### 2. Control Viteză (Velocity Control)

```python
pid = PIDController(
    kp=2.0,
    ki=0.5,
    kd=0.1,
    setpoint=desired_velocity,
    output_limits=(0, 100)
)

current_velocity = read_encoder_velocity()
motor_power = pid.update(current_velocity, dt=0.02)
```

### 3. Control Poziție (Position Control)

```python
pid = PIDController(
    kp=3.0,
    ki=0.05,
    kd=1.5,
    setpoint=target_position,
    output_limits=(-50, 50)
)

current_position = read_position()
velocity_command = pid.update(current_position)
```

### 4. Differential Drive (Robot cu 2 roți)

```python
left_motor = RobotMotorPID(kp=1.5, ki=0.2, kd=0.1, max_speed=100)
right_motor = RobotMotorPID(kp=1.5, ki=0.2, kd=0.1, max_speed=100)

# Pentru mers drept
left_power = left_motor.compute_motor_speed(target_speed, left_encoder)
right_power = right_motor.compute_motor_speed(target_speed, right_encoder)
```

## Parametri PID

### Ce face fiecare parametru?

- **Kp (Proportional)**: Răspuns la eroarea curentă
  - Valori mari = răspuns rapid, dar poate oscila
  - Valori mici = răspuns lent, dar stabil

- **Ki (Integral)**: Elimină eroarea de steady-state
  - Valori mari = corectare rapidă, dar poate cauza overshoot
  - Valori mici = corectare lentă, mai stabilă

- **Kd (Derivative)**: Reduce oscilațiile
  - Valori mari = amortizare puternică
  - Valori mici = mai puțină amortizare

### Cum să tuiezi PID-ul?

1. **Start cu Kp doar**:
   - Setează Ki=0, Kd=0
   - Crește Kp până sistemul răspunde bine, dar oscilează

2. **Adaugă Kd**:
   - Crește Kd pentru a reduce oscilațiile
   - Găsește balans între rapiditate și stabilitate

3. **Adaugă Ki**:
   - Adaugă Ki mic pentru a elimina eroarea finală
   - Atenție la windup!

## API Reference

### PIDController

#### Constructor
```python
PIDController(
    kp=1.0,                          # Proportional gain
    ki=0.0,                          # Integral gain
    kd=0.0,                          # Derivative gain
    setpoint=0.0,                    # Target value
    output_limits=None,              # (min, max) tuple
    sample_time=None                 # Fixed update interval
)
```

#### Metode Principale

- `update(measured_value, dt=None)` - Calculează output-ul PID
- `set_tunings(kp, ki, kd)` - Actualizează parametrii
- `set_setpoint(setpoint)` - Schimbă valoarea țintă
- `reset()` - Resetează starea internă
- `get_components()` - Returnează (P, I, D) individual
- `set_output_limits(min, max)` - Setează limite output

#### Proprietăți

- `integral` - Valoarea curentă a integratorului
- `error` - Ultima eroare calculată

### RobotMotorPID

#### Constructor
```python
RobotMotorPID(
    kp=1.0,
    ki=0.0,
    kd=0.0,
    max_speed=100.0
)
```

#### Metode

- `compute_motor_speed(target, current, dt=None)` - Calculează viteza motorului
- `reset()` - Resetează controllerul

## Rulare Exemple

Proiectul include exemple detaliate pentru diferite aplicații:

```bash
python example_usage.py
```

Exemplele acoperă:
- Line following
- Velocity control
- Differential drive
- Position control
- PID tuning

## Caracteristici Avansate

### Anti-Windup
Controllerul include protecție anti-windup automată pentru a preveni saturarea integratorului când output-ul atinge limitele.

### Sample Time
Poți seta un interval fix de actualizare pentru consistență:

```python
pid = PIDController(kp=1.0, ki=0.1, kd=0.05, sample_time=0.01)
```

### Output Limits
Protejează hardware-ul setând limite pentru output:

```python
pid.set_output_limits(-100, 100)
```

## Tips & Tricks

1. **Începe simplu**: Start cu doar Kp, apoi adaugă D și I
2. **Testează individual**: Testează fiecare motor/actuator separat
3. **Monitorizează componentele**: Folosește `get_components()` pentru debugging
4. **Folosește limite**: Întotdeauna setează `output_limits` pentru siguranță
5. **Reset când schimbi setpoint-ul dramatic**: Apelează `reset()` pentru a evita jump-uri

## Aplicații Robotice

Acest PID controller este perfect pentru:

- 🤖 Mobile robots (differential drive, mecanum)
- 📏 Line following robots
- 🎯 Position control (servos, stepper motors)
- ⚡ Velocity control (DC motors)
- 🦾 Robot arms (joint control)
- 🚁 Drones (altitude, attitude control)
- 🏎️ Balancing robots
- 🎮 Any closed-loop control system

## Licență

MIT License - Liber de utilizat în proiecte personale și comerciale.

## Contribuții

Contribuțiile sunt binevenite! Deschide un issue sau pull request.

## Autor

Created with ❤️ for the robotics community
