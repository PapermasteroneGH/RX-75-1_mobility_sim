# RX-75 GunTank Mobility Simulation

A Python-based simulation tool for analyzing the mobility and dynamics performance of the RX-75 GunTank prototype.

## Features

- **Longitudinal dynamics simulation** - Models vehicle acceleration, velocity, and distance over time
- **Performance metrics** - Calculates maximum speed, gradeability, drawbar pull, and range
- **Resistance modeling** - Includes rolling resistance, grade resistance, and aerodynamic drag
- **Visualization** - Generates plots for velocity, distance, and power vs. time

## Requirements

- Python 3.11+
- numpy
- matplotlib

## Installation

```bash
pip install numpy matplotlib
```

## Usage

### Running the Simulation

Simply execute the script:

```bash
python mobility_sim.py
```

The simulation will:
1. Compute and display key performance metrics in the terminal
2. Generate a plot showing acceleration, distance, and power over time
3. Save the plot as `guntank_mobility_simulation.png`

### Output Metrics

The program outputs:
- **Mass**: Vehicle mass in kg
- **Total tractive force at stall**: Maximum pulling force when stationary
- **Maximum speed**: Terminal velocity on flat hard surface (m/s and km/h)
- **Maximum gradeability**: Steepest grade maintainable at 0.3 m/s (degrees and %)
- **Drawbar pull**: Net pulling force available at 0.5 m/s on flat ground
- **Estimated range**: Maximum travel distance at various speeds
- **Static rollover angle**: Critical angle for lateral rollover

### Customizing Parameters

Edit the `GuntankParams` class in `mobility_sim.py` to modify:

| Parameter | Description | Default |
|-----------|-------------|---------|
| `mass` | Vehicle mass (kg) | 10.0 |
| `motor_torque_per_side` | Torque per motor (Nm) | 4.5 |
| `gear_ratio` | Motor gear ratio | 50.0 |
| `wheel_radius` | Wheel/sprocket radius (m) | 0.06 |
| `n_motors` | Number of drive motors | 2 |
| `drivetrain_efficiency` | Drivetrain efficiency (0-1) | 0.85 |
| `rolling_resistance_coeff` | Rolling resistance coefficient | 0.08 |
| `battery_voltage` | Battery voltage (V) | 7.4 |
| `battery_capacity_ah` | Battery capacity (Ah) | 3.0 |
| `max_speed_limit` | Speed limit (m/s) | 3.0 |

### Example Output

```
===== RX-75 GunTank Mobility & Dynamics (Python Simulation) =====
Mass: 10.0 kg
Total tractive force at stall: 6375.0 N

Maximum speed on flat hard surface: 6.37 m/s (22.92 km/h)
Maximum gradeability (maintaining 0.3 m/s): 45.0 degrees (100%)
Drawbar pull at 0.5 m/s, flat: 6367.2 N

Estimated range (flat, hard surface):
  0.5 m/s (1.8 km/h) -> 8.65 km
  1.0 m/s (3.6 km/h) -> 8.62 km
  1.5 m/s (5.4 km/h) -> 8.57 km

Static rollover angle (lateral): 14.0 degrees
```

## License

MIT License