import numpy as np
import matplotlib.pyplot as plt

# ------------------------------------------------------------
# 1. Vehicle Parameters (SI units)
# ------------------------------------------------------------
class GuntankParams:
    # Mass & geometry
    mass = 10.0                # kg (prototype)
    g = 9.81                   # m/s^2
    track_contact_length = 0.45 # m
    track_width = 0.05          # m
    cog_height = 0.10           # m
    track_base = 0.55           # m (distance between front/rear sprocket centres)
    
    # Drivetrain
    motor_torque_per_side = 4.5   # Nm per motor
    gear_ratio = 50.0
    wheel_radius = 0.06           # m (sprocket pitch radius)
    # Total tractive effort at ground:
    #   torque_total = 2 * motor_torque_per_side * gear_ratio
    #   tractive_force = torque_total / wheel_radius
    n_motors = 2
    
    # Efficiency
    drivetrain_efficiency = 0.85
    
    # Resistance coefficients
    rolling_resistance_coeff = 0.08    # dimensionless (hard surface: 0.02-0.05; soft soil: 0.1-0.3)
    air_drag_coeff = 0.5               # Cd
    frontal_area = 0.12                # m^2 (approx)
    air_density = 1.225                # kg/m^3
    
    # Battery
    battery_voltage = 7.4              # V (2S Li-ion)
    battery_capacity_ah = 3.0          # Ah
    total_battery_energy_wh = battery_voltage * battery_capacity_ah   # Wh
    total_battery_energy_j = total_battery_energy_wh * 3600            # J
    
    # Control limit (maximum speed in m/s, set by motor RPM or safety)
    max_speed_limit = 3.0              # m/s (~10.8 km/h)
    
# ------------------------------------------------------------
# 2. Helper functions for forces
# ------------------------------------------------------------
def tractive_force(params, velocity):
    """
    Maximum tractive force that the motors can deliver at the current velocity.
    Assumes permanent magnet DC motors with linear torque-speed characteristic.
    If velocity is zero, stall torque is used.
    """
    max_motor_torque_total = params.n_motors * params.motor_torque_per_side * params.gear_ratio
    max_tractive_force_stall = max_motor_torque_total / params.wheel_radius
    # Free speed (no load) – approximate from max speed limit
    free_speed = params.max_speed_limit
    if free_speed <= 0:
        free_speed = 2.5
    # Linear derating
    speed_fraction = min(1.0, velocity / free_speed)
    force = max_tractive_force_stall * (1 - speed_fraction)
    force *= params.drivetrain_efficiency
    return max(0.0, force)

def rolling_resistance(params, slope_angle_rad=0.0):
    """Rolling resistance (dependent on normal force, which varies with slope)."""
    normal_force = params.mass * params.g * np.cos(slope_angle_rad)
    return params.rolling_resistance_coeff * normal_force

def grade_resistance(params, slope_angle_rad):
    """Component of weight acting along the slope."""
    return params.mass * params.g * np.sin(slope_angle_rad)

def aerodynamic_drag(params, velocity):
    """Simple quadratic drag."""
    if velocity <= 0:
        return 0.0
    return 0.5 * params.air_drag_coeff * params.air_density * params.frontal_area * velocity**2

def acceleration_force_from_resistance(total_resistance, tractive_force):
    """Net force available for acceleration."""
    return tractive_force - total_resistance

# ------------------------------------------------------------
# 3. Longitudinal dynamics simulation (time stepping)
# ------------------------------------------------------------
def simulate_motion(params, slope_angle_deg=0.0, duration=60.0, dt=0.01, initial_vel=0.0):
    """
    Simulate vehicle accelerating on a constant slope.
    Returns time array, velocity array, distance array, power array, energy array.
    """
    slope_rad = np.radians(slope_angle_deg)
    time = np.arange(0.0, duration + dt, dt)
    n_steps = len(time)
    vel = np.zeros(n_steps)
    dist = np.zeros(n_steps)
    power = np.zeros(n_steps)
    energy = np.zeros(n_steps)
    
    vel[0] = initial_vel
    for i in range(n_steps - 1):
        v = vel[i]
        # Forces
        Ft = tractive_force(params, v)
        Fr = rolling_resistance(params, slope_rad)
        Fg = grade_resistance(params, slope_rad)
        Fa = aerodynamic_drag(params, v)
        total_resistance = Fr + Fg + Fa
        
        # Net force
        Fnet = Ft - total_resistance
        
        # Acceleration (cannot go backward if braking not modelled)
        if Fnet < 0 and v <= 0.01:
            a = 0.0
            vel[i+1] = 0.0
        else:
            a = Fnet / params.mass
            vel[i+1] = max(0.0, v + a * dt)
        
        # Position and power
        dist[i+1] = dist[i] + 0.5 * (vel[i] + vel[i+1]) * dt
        power[i] = Ft * v   # mechanical power at tracks
        if i > 0:
            energy[i] = energy[i-1] + power[i] * dt
        else:
            energy[i] = 0.0
    
    # Fill last power/energy values
    power[-1] = tractive_force(params, vel[-1]) * vel[-1]
    energy[-1] = energy[-2] + power[-1] * dt if n_steps > 1 else 0.0
    
    return time, vel, dist, power, energy

# ------------------------------------------------------------
# 4. Extract key performance metrics
# ------------------------------------------------------------
def compute_max_speed(params, slope_deg=0.0, duration=60.0):
    """Find terminal velocity on a given slope by simulation."""
    _, vel, _, _, _ = simulate_motion(params, slope_angle_deg=slope_deg, duration=duration)
    return np.max(vel)

def compute_max_grade(params, target_vel_ms=0.5, duration=60.0):
    """
    Find maximum grade (degrees) that the vehicle can climb while maintaining at least
    'target_vel_ms' (avoid numerical stall). Uses binary search.
    """
    low, high = 0.0, 45.0  # degrees
    for _ in range(15):
        mid = (low + high) / 2.0
        _, vel, _, _, _ = simulate_motion(params, slope_angle_deg=mid, duration=duration)
        if np.mean(vel[-10:]) >= target_vel_ms:
            low = mid
        else:
            high = mid
    return (low + high) / 2.0

def compute_drawbar_pull(params, slope_deg=0.0, velocity=0.5, dt_small=0.01):
    """
    Drawbar pull = tractive_force - total_resistance at steady velocity.
    Uses a PI-like control to find the required throttle? Simpler:
    Run simulation until steady state at that slope, then average.
    """
    # Approximate by iterating until velocity is close to target
    sim_time = 20.0
    _, vel, _, power, _ = simulate_motion(params, slope_angle_deg=slope_deg, duration=sim_time, dt=dt_small)
    # find index where velocity is near target (within 5%)
    idx = np.argmin(np.abs(vel - velocity))
    v_steady = vel[idx]
    # recompute forces at that velocity
    Ft = tractive_force(params, v_steady)
    slope_rad = np.radians(slope_deg)
    Fr = rolling_resistance(params, slope_rad)
    Fg = grade_resistance(params, slope_rad)
    Fa = aerodynamic_drag(params, v_steady)
    total_res = Fr + Fg + Fa
    dp = Ft - total_res
    return max(0.0, dp)

def compute_range(params, constant_speed_ms=1.0, slope_deg=0.0):
    """
    Estimate maximum range on flat ground at constant speed.
    Power consumption = Ft * v (mechanical) but electrical power = mechanical / eff.
    Then range = (battery_energy_wh * 3600) / (power_electrical) * speed
    """
    # At constant speed, traction force equals total resistance
    slope_rad = np.radians(slope_deg)
    Fr = rolling_resistance(params, slope_rad)
    Fg = grade_resistance(params, slope_rad)
    Fa = aerodynamic_drag(params, constant_speed_ms)
    Ft_required = Fr + Fg + Fa
    # Mechanical power
    P_mech = Ft_required * constant_speed_ms
    # Electrical power drawn from battery
    P_elec = P_mech / params.drivetrain_efficiency
    if P_elec <= 0:
        return float('inf')
    # Total energy in Joules
    E_total_j = params.total_battery_energy_j
    time_hours = E_total_j / P_elec / 3600.0
    range_km = constant_speed_ms * time_hours * 3600 / 1000.0
    return range_km

# ------------------------------------------------------------
# 5. Main execution: compute all metrics and plot
# ------------------------------------------------------------
if __name__ == "__main__":
    p = GuntankParams()
    
    print("===== RX-75 GunTank Mobility & Dynamics (Python Simulation) =====")
    print(f"Mass: {p.mass} kg")
    print(f"Total tractive force at stall: {tractive_force(p, 0.0):.1f} N")
    
    # 5.1 Maximum speed on flat
    vmax_flat = compute_max_speed(p, slope_deg=0.0)
    print(f"\nMaximum speed on flat hard surface: {vmax_flat:.2f} m/s ({vmax_flat*3.6:.2f} km/h)")
    
    # 5.2 Gradeability
    max_grade_deg = compute_max_grade(p, target_vel_ms=0.3)
    print(f"Maximum gradeability (maintaining 0.3 m/s): {max_grade_deg:.1f} degrees ({np.tan(np.radians(max_grade_deg))*100:.0f}%)")
    
    # 5.3 Drawbar pull at low speed (0.5 m/s, flat)
    dp_flat = compute_drawbar_pull(p, slope_deg=0.0, velocity=0.5)
    print(f"Drawbar pull at 0.5 m/s, flat: {dp_flat:.1f} N")
    
    # 5.4 Range at various speeds (flat)
    print("\nEstimated range (flat, hard surface):")
    for speed_ms in [0.5, 1.0, 1.5]:
        rng_km = compute_range(p, constant_speed_ms=speed_ms)
        print(f"  {speed_ms:.1f} m/s ({speed_ms*3.6:.1f} km/h) -> {rng_km:.2f} km")
    
    # 5.5 Simulate acceleration profile on flat ground
    t, v, d, pwr, ener = simulate_motion(p, slope_angle_deg=0.0, duration=20.0)
    
    # Plot results
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].plot(t, v)
    axes[0].set_ylabel("Velocity (m/s)")
    axes[0].grid(True)
    axes[0].set_title("Acceleration on flat ground")
    
    axes[1].plot(t, d)
    axes[1].set_ylabel("Distance (m)")
    axes[1].grid(True)
    
    axes[2].plot(t, pwr)
    axes[2].set_ylabel("Mechanical power (W)")
    axes[2].set_xlabel("Time (s)")
    axes[2].grid(True)
    
    plt.tight_layout()
    plt.savefig("guntank_mobility_simulation.png", dpi=150)
    plt.show()
    
    # Optional: Compute static rollover angle
    rollover_deg = np.degrees(np.arctan(p.track_width / (2 * p.cog_height)))
    print(f"\nStatic rollover angle (lateral): {rollover_deg:.1f} degrees")