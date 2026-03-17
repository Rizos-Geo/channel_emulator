#!/usr/bin/env python3
"""
Plot a 5G NTN link with an interactive Orbit.
 - Reads Satellite/UE coords from files.
 - Generates a visual orbit path.
 - Includes a Slider to move the satellite along the orbit.
 - Includes a BUTTON to switch between LEO and GEO orbits dynamically.
 - Updates X, Y, Z, Delay, and Suggested Delay in the Telemetry Box.
 - PRINTS YAML-formatted coordinates + Integer Suggested Delay to terminal.
"""

import os
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.widgets import Slider, Button
import yaml
import configparser

# -------------------------
# USER: set these paths
# -------------------------
yaml_file = "/home/george/Desktop/6G_RAN-time_advance_doppler/geo_ntn.yml"
ue_cfg_file = "/home/george/Desktop/6G_RAN-time_advance_doppler/ue_zmq_geo.conf"
# -------------------------

C_KM_S = 299792.458  # speed of light in km/s
R_EARTH_KM = 6378.137 # Earth Radius

# Standard Altitudes for Switching
ALT_LEO_TARGET_KM = 700.0
ALT_GEO_TARGET_KM = 35786.0

def load_satellite_from_yaml(path, entry_path=("ntn", "ephemeris_info_ecef")):
    if not os.path.isfile(path):
        print(f"Warning: {path} not found. Using dummy coords.")
        return np.array([0.0, 7000.0, 0.0]) 

    with open(path, "r") as f:
        cfg = yaml.safe_load(f)
    node = cfg
    for k in entry_path:
        if k not in node:
            raise KeyError(f"Missing key '{k}' in YAML at {entry_path}")
        node = node[k]
    pos_m = np.array([
        float(node["pos_x"]),
        float(node["pos_y"]),
        float(node["pos_z"]),
    ], dtype=float)
    pos_km = pos_m / 1000.0
    return pos_km

def load_ue_from_ini(path, section="ntn_ground_position"):
    if not os.path.isfile(path):
        print(f"Warning: {path} not found. Using dummy coords.")
        return 40.0, 22.0, 0.0, 15.36 # Default fallback

    cfg = configparser.ConfigParser()
    cfg.optionxform = str
    cfg.read(path)
    
    # Load Position
    lat = 0.0
    lon = 0.0
    alt_km = 0.0
    if section in cfg:
        sec = cfg[section]
        lat = float(sec.get("latitude") or sec.get("lat") or 0.0)
        lon = float(sec.get("longitude") or sec.get("lon") or 0.0)
        alt_raw = float(sec.get("altitude") or sec.get("alt") or 0.0)
        alt_km = alt_raw / 1000.0

    # Load Sample Rate (for Suggested Delay calc)
    srate_mhz = 15.36 # Default
    if "rf" in cfg:
        val = cfg["rf"].get("srate")
        if val:
            srate_mhz = float(val) / 1e6

    return lat, lon, alt_km, srate_mhz

def lla_to_ecef(lat, lon, alt):
    a = R_EARTH_KM 
    e = 0.08181919
    lat_rad = np.radians(lat)
    lon_rad = np.radians(lon)
    N = a / np.sqrt(1 - (e**2) * (np.sin(lat_rad)**2))
    x = (N + alt) * np.cos(lat_rad) * np.cos(lon_rad)
    y = (N + alt) * np.cos(lat_rad) * np.sin(lon_rad)
    z = ((1 - e**2) * N + alt) * np.sin(lat_rad)
    return np.array([x, y, z])

def draw_earth(ax, radius_km=6371.0):
    u, v = np.mgrid[0:2*np.pi:40j, 0:np.pi:20j]
    x = radius_km * np.cos(u) * np.sin(v)
    y = radius_km * np.sin(u) * np.sin(v)
    z = radius_km * np.cos(v)
    ax.plot_wireframe(x, y, z, color='gray', alpha=0.2)

def generate_orbit_vectors(start_pos):
    """
    Generate basis vectors (u, v) and Radius for a circular orbit.
    """
    r_mag = np.linalg.norm(start_pos)
    u = start_pos / r_mag  # Unit vector pointing to satellite

    # Create a vector perpendicular to u to define the plane.
    east_vec = np.cross(np.array([0,0,1]), u)
    if np.linalg.norm(east_vec) < 0.01:
        east_vec = np.array([1, 0, 0])
    east_unit = east_vec / np.linalg.norm(east_vec)

    # v_unit is perpendicular to Position(u) and East.
    v_unit = np.cross(u, east_unit)
    v_unit = v_unit / np.linalg.norm(v_unit)

    return r_mag, u, v_unit

def get_orbit_category(pos_vec):
    dist_from_center = np.linalg.norm(pos_vec)
    altitude_km = dist_from_center - R_EARTH_KM
    
    if altitude_km < 2000:
        return "LEO", altitude_km
    elif 2000 <= altitude_km < 35000:
        return "MEO", altitude_km
    else:
        return "GEO/HEO", altitude_km

def main():
    # 1. Load Data
    sat_pos_orig = load_satellite_from_yaml(yaml_file)
    ue_lat, ue_lon, ue_alt_km, srate_mhz = load_ue_from_ini(ue_cfg_file)
    ue_pos = lla_to_ecef(ue_lat, ue_lon, ue_alt_km)

    # 2. Setup Orbit Geometry (Original)
    R_orig, u_vec, v_vec = generate_orbit_vectors(sat_pos_orig)

    # 3. Determine Alternative Orbit
    # Calculate altitude of original point
    alt_orig = R_orig - R_EARTH_KM
    
    if alt_orig > 10000:
        # If original is high (GEO/MEO), target is LEO
        target_name = "LEO"
        R_alt = R_EARTH_KM + ALT_LEO_TARGET_KM
    else:
        # If original is low (LEO), target is GEO
        target_name = "GEO"
        R_alt = R_EARTH_KM + ALT_GEO_TARGET_KM

    # State Variable: Which Radius are we currently using?
    # We use a mutable list [current_radius] so inner functions can modify it
    state = {
        'R_current': R_orig,
        'mode': 'Original'
    }

    # 4. Setup Plot
    fig = plt.figure(figsize=(12, 9))
    plt.subplots_adjust(bottom=0.20)
    
    ax = fig.add_subplot(111, projection='3d')
    draw_earth(ax)

    # Create Line Data for Orbit (Placeholder, updated in function)
    orbit_line, = ax.plot([], [], [], c='gray', linestyle=':', label='Orbit Path')
    
    def update_orbit_drawing():
        theta_line = np.linspace(0, 2*np.pi, 100)
        curr_R = state['R_current']
        ox = curr_R * (np.outer(np.cos(theta_line), u_vec[0]) + np.outer(np.sin(theta_line), v_vec[0]))
        oy = curr_R * (np.outer(np.cos(theta_line), u_vec[1]) + np.outer(np.sin(theta_line), v_vec[1]))
        oz = curr_R * (np.outer(np.cos(theta_line), u_vec[2]) + np.outer(np.sin(theta_line), v_vec[2]))
        orbit_line.set_data(ox.flatten(), oy.flatten())
        orbit_line.set_3d_properties(oz.flatten())

    update_orbit_drawing() # Initial Draw

    # Plot Objects
    sat_scatter = ax.scatter([sat_pos_orig[0]], [sat_pos_orig[1]], [sat_pos_orig[2]],
                             c='red', s=200, marker='*', label='Satellite')
    
    ax.scatter(ue_pos[0], ue_pos[1], ue_pos[2],
               c='blue', s=100, marker='^', label='UE')

    link_line, = ax.plot([ue_pos[0], sat_pos_orig[0]],
                         [ue_pos[1], sat_pos_orig[1]],
                         [ue_pos[2], sat_pos_orig[2]],
                         c='green', linestyle='--', linewidth=2, label='5G Link')

    ax.set_xlabel('X (km)')
    ax.set_ylabel('Y (km)')
    ax.set_zlabel('Z (km)')
    ax.set_title("5G NTN Orbit Simulation")

    # Telemetry Box
    stats_text = ax.text2D(0.02, 0.95, "", transform=ax.transAxes, 
                           verticalalignment='top', 
                           bbox=dict(boxstyle='round', facecolor='white', alpha=0.9))

    # Initial View Limits
    mid = (sat_pos_orig + ue_pos) / 2.0
    span = 30000.0
    ax.set_xlim(mid[0] - span, mid[0] + span)
    ax.set_ylim(mid[1] - span, mid[1] + span)
    ax.set_zlim(mid[2] - span, mid[2] + span)
    ax.legend(loc='upper right')

    # 5. Interactive Update Logic
    def update_plot(val):
        theta = np.radians(slider.val)
        curr_R = state['R_current']

        # Calculate new Satellite Position based on CURRENT Radius
        new_sat = curr_R * (np.cos(theta) * u_vec + np.sin(theta) * v_vec)

        # Update Satellite Scatter plot
        sat_scatter._offsets3d = ([new_sat[0]], [new_sat[1]], [new_sat[2]])

        # Update Link Line
        link_line.set_data([ue_pos[0], new_sat[0]], [ue_pos[1], new_sat[1]])
        link_line.set_3d_properties([ue_pos[2], new_sat[2]])

        # Recalculate Physics
        dist_km = np.linalg.norm(new_sat - ue_pos)
        one_way_us = (dist_km / C_KM_S) * 1e6
        k_offset = int(round(one_way_us * 2 / 1000))

        # Suggested Delay Formula:
        sug_delay = one_way_us + (10.5 + 23.0/srate_mhz)
        sug_delay_int = int(round(sug_delay))

        # Orbit Category
        cat_name, alt_val = get_orbit_category(new_sat)

        # Convert to Meters (Integer) for Output
        pos_x_m = int(new_sat[0] * 1000)
        pos_y_m = int(new_sat[1] * 1000)
        pos_z_m = int(new_sat[2] * 1000)

        # --- UPDATE TEXT BOX (GUI) ---
        info_str = (f"Sat Coordinates (ECEF):\n"
                    f" X: {new_sat[0]:10.2f} km\n"
                    f" Y: {new_sat[1]:10.2f} km\n"
                    f" Z: {new_sat[2]:10.2f} km\n"
                    f"--------------------\n"
                    f"Mode:            {state['mode']}\n"
                    f"Category:        {cat_name}\n"
                    f"Altitude:        {alt_val:.1f} km\n"
                    f"Link Distance:   {dist_km:.2f} km\n"
                    f"1-Way Delay:     {one_way_us:.1f} µs\n"
                    f"Suggested Delay: {sug_delay:.1f} µs\n"
                    f"k_offset (RTT):  {k_offset} ms\n"
                    f"Sample Rate:     {srate_mhz} MHz")
        
        stats_text.set_text(info_str)
        
        # --- PRINT TO TERMINAL (FOR COPYING) ---
        print("\n--- Copy below for YAML ---")
        print(f"  # Orbit Category: {cat_name} (Alt: {alt_val:.0f} km)")
        print(f"  pos_x: {pos_x_m:<12} # m (integer)")
        print(f"    pos_y: {pos_y_m:<12} # m")
        print(f"    pos_z: {pos_z_m:<12} # m")
        print(f"    # Suggested Delay: {sug_delay_int:<12} (integer µs)")
        
        fig.canvas.draw_idle()

    # 6. Add Slider Widget
    ax_slider = plt.axes([0.20, 0.05, 0.50, 0.03], facecolor='lightgoldenrodyellow')
    slider = Slider(
        ax=ax_slider,
        label='Orbit Position (Deg)',
        valmin=0,
        valmax=360,
        valinit=0,
        valstep=1
    )
    slider.on_changed(update_plot)

    # 7. Add Button Widget
    ax_button = plt.axes([0.80, 0.05, 0.15, 0.04])
    btn = Button(ax_button, f'Switch to {target_name}')

    def toggle_orbit(event):
        # Toggle Logic
        if state['R_current'] == R_orig:
            state['R_current'] = R_alt
            state['mode'] = target_name
            btn.label.set_text("Switch to Original")
        else:
            state['R_current'] = R_orig
            state['mode'] = "Original"
            btn.label.set_text(f"Switch to {target_name}")
        
        # Redraw orbit line
        update_orbit_drawing()
        # Trigger update of satellite position
        update_plot(slider.val)

    btn.on_clicked(toggle_orbit)
    
    # Run once to set initial text
    update_plot(0)

    print("Close the plot window to exit.")
    plt.show()

if __name__ == "__main__":
    main()
