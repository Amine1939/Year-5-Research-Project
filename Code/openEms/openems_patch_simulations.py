# 2.44 GHz probe-fed patch antenna with formula design, openEMS tuning and far field calculations
#
# Run in Ubuntu (WSL), from the folder that holds this file:
#
# Needs:  openEMS with its Python interface, numpy, scipy, matplotlib
# Saves:  design_runs.csv      one row per tuning run
#         design_s11.png       S11 of every tuning run
#         design_farfield.csv  -10 dB band, directivity, efficiency and gain of the final design

import os
import shutil

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from CSXCAD import ContinuousStructure
from openEMS import openEMS
from openEMS.physical_constants import C0, EPS0
from scipy.integrate import quad
from scipy.special import j0

# Specification
F_TARGET = 2.44e9        # target resonance (Hz)
ER = 4.4                 # FR4 relative permittivity
TAND = 0.02              # FR4 loss tangent
H = 1.6                  # board thickness (mm)
BOARD = 100.0            # side of the square board and ground plane (mm)
Z0 = 50.0                # cable impedance (ohm)

# Tuning rules
F_TOL = 10e6             # largest accepted resonance error (Hz)
R_TOL = 5.0              # largest accepted resistance error (ohm)
FEED_STEP = 1.0          # feed movement per run (mm)
L_STEP = 0.1             # L is rounded to this step (mm)
MAX_RUNS = 10            # stop if the design has not settled by then

# Simulation settings
F_CENTRE = 2.45e9        # centre of the Gaussian pulse (Hz)
F_SPAN = 0.6e9           # pulse covers F_CENTRE +/- F_SPAN (Hz)
CELLS = 20               # mesh cells per wavelength at the highest frequency
CELLS_FINE = 30          # finer mesh for the convergence check
END_LEVEL = 1e-4         # stop once the field energy falls to this fraction (-40 dB)
FREQS = np.linspace(2.0e9, 2.9e9, 901)    # output frequencies, 1 MHz apart (Hz)

HERE = os.path.dirname(os.path.abspath(__file__))    # folder that holds this file


# Stage 1: patch size and feed point from the transmission-line model
def design_formulas():
    h = H * 1e-3                                        # board thickness (m)
    W = C0 / (2 * F_TARGET) * np.sqrt(2 / (ER + 1))     # patch width
    e_eff = (ER + 1) / 2 + (ER - 1) / 2 * (1 + 12 * h / W) ** -0.5    # effective permittivity
    dL = 0.412 * h * (e_eff + 0.3) * (W / h + 0.264) / (
        (e_eff - 0.258) * (W / h + 0.8))                # fringing extension at each edge
    L_eff = C0 / (2 * F_TARGET * np.sqrt(e_eff))        # effective length (half a wavelength)
    L = L_eff - 2 * dL                                  # physical length
    k0 = 2 * np.pi * F_TARGET / C0                      # free-space wavenumber

    # Slot radiation term shared by G1 and G12
    def slot(t):
        return (np.sin(k0 * W / 2 * np.cos(t)) / np.cos(t)) ** 2 * np.sin(t) ** 3

    # Same term with the coupling between the two slots
    def coupled(t):
        return slot(t) * j0(k0 * L * np.sin(t))

    mid = [np.pi / 2]                                   # point where cos(t) = 0
    G1 = quad(slot, 0, np.pi, points=mid)[0] / (120 * np.pi ** 2)         # self-conductance
    G12 = quad(coupled, 0, np.pi, points=mid)[0] / (120 * np.pi ** 2)     # mutual conductance
    R_edge = 1 / (2 * (G1 + G12))                       # resistance at the patch edge
    y0 = L / np.pi * np.arccos(np.sqrt(Z0 / R_edge))    # 50 ohm point, from the edge
    feed = L / 2 - y0                                   # 50 ohm point, from the centre

    print(f'Formulas: W {W * 1e3:.2f} mm, L {L * 1e3:.2f} mm, e_eff {e_eff:.3f}, '
          f'dL {dL * 1e3:.3f} mm, edge {R_edge:.0f} ohm, feed {feed * 1e3:.2f} mm from centre')
    return W * 1e3, L * 1e3, feed * 1e3, L_eff * 1e3    # all in mm


# One openEMS run; also finds the far field if a frequency is given
def simulate(L, W, feed, name, cells=CELLS, far_field_at=None):
    folder = os.path.join(HERE, 'runs', name)           # temporary folder for this run
    os.makedirs(os.path.dirname(folder), exist_ok=True)

    # Solver
    fdtd = openEMS(NrTS=40000, EndCriteria=END_LEVEL)   # at most 40,000 time steps
    fdtd.SetGaussExcite(F_CENTRE, F_SPAN)               # Gaussian pulse
    fdtd.SetBoundaryCond(['MUR'] * 6)                   # absorbing walls on all six sides

    # Geometry and mesh
    model = ContinuousStructure()                       # empty model
    fdtd.SetCSX(model)                                  # link the model to the solver
    mesh = model.GetGrid()                              # mesh of the model
    mesh.SetDeltaUnit(1e-3)                             # work in mm
    cell = C0 / (F_CENTRE + F_SPAN) / 1e-3 / cells      # largest cell size (mm)
    mesh.AddLine('x', [-130, 130])                      # air box, along L
    mesh.AddLine('y', [-130, 130])                      # air box, along W
    mesh.AddLine('z', [-60, 120])                       # air box, behind and in front

    # Copper patch on the front of the board
    patch = model.AddMetal('patch')
    patch.AddBox([-L / 2, -W / 2, H], [L / 2, W / 2, H], priority=10)
    fdtd.AddEdges2Grid(dirs='xy', properties=patch, metal_edge_res=cell / 2)    # finer at edges

    # FR4 board, with its loss entered as a conductivity
    kappa = 2 * np.pi * F_TARGET * EPS0 * ER * TAND     # conductivity (S/m)
    fr4 = model.AddMaterial('FR4', epsilon=ER, kappa=kappa)
    fr4.AddBox([-BOARD / 2, -BOARD / 2, 0], [BOARD / 2, BOARD / 2, H], priority=0)
    mesh.AddLine('z', np.linspace(0, H, 5))             # four cells through the board

    # Copper ground plane on the back of the board
    ground = model.AddMetal('ground')
    ground.AddBox([-BOARD / 2, -BOARD / 2, 0], [BOARD / 2, BOARD / 2, 0], priority=10)
    fdtd.AddEdges2Grid(dirs='xy', properties=ground)    # mesh lines on the board edges

    # 50 ohm probe feed from the ground plane to the patch
    port = fdtd.AddLumpedPort(1, Z0, [feed, 0, 0], [feed, 0, H], 'z', 1.0,
                              priority=5, edges2grid='xy')
    mesh.AddLine('x', [feed - 0.5, feed + 0.5])         # finer mesh around the probe
    mesh.AddLine('y', [-0.5, 0.5])
    mesh.SmoothMeshLines('all', cell, 1.4)              # fill in the rest of the mesh

    # Box around the antenna that records the fields for the far field
    if far_field_at:
        box = fdtd.CreateNF2FFBox(frequency=[far_field_at])

    # Run the solver and read the port
    fdtd.Run(folder, cleanup=True, verbose=0)
    port.CalcPort(folder, FREQS)                        # voltages and currents at the probe
    s11 = 20 * np.log10(np.abs(port.uf_ref / port.uf_inc))    # reflection (dB)
    z = port.uf_tot / port.if_tot                       # input impedance (ohm)
    i = np.argmin(s11)                                  # resonance is the lowest S11
    dip = FREQS[i], z[i].real, z[i].imag, s11[i]        # resonance, R, X and S11 there

    # Far field in the two main planes
    far = None
    if far_field_at:
        theta = np.arange(-180.0, 180.0, 2.0)           # angle from boresight (degrees)
        phi = [0.0, 90.0]                               # planes along L and along W
        res = box.CalcNF2FF(folder, far_field_at, theta, phi, center=[0, 0, H * 1e-3])
        p_in = np.interp(far_field_at, FREQS, port.P_acc)    # power accepted at the probe
        D = 10 * np.log10(res.Dmax[0])                  # directivity (dBi)
        eff = res.Prad[0] / p_in                        # radiated power / accepted power
        far = D, eff, D + 10 * np.log10(eff)            # directivity, efficiency, gain

    os.chdir(HERE)                                      # leave the run folder
    shutil.rmtree(folder, ignore_errors=True)           # delete the large field files
    return s11, dip, far


# Work out the next L and feed from the last result
def next_step(L, feed, f_res, R, mhz_per_mm):
    if abs(f_res - F_TARGET) > F_TOL:                   # resonance out of tolerance: correct L
        error = (f_res - F_TARGET) / 1e6                # resonance error (MHz)
        change = round(error / mhz_per_mm / L_STEP) * L_STEP    # change in L (mm)
        L = round((L + change) / L_STEP) * L_STEP       # new L, rounded
    if R < Z0 - R_TOL:                                  # resistance too low: move the feed out
        feed = round(feed) + FEED_STEP
    elif R > Z0 + R_TOL:                                # resistance too high: move the feed in
        feed = round(feed) - FEED_STEP
    return L, feed


# Save the results table, the final design values and the graph
def save_results(rows, curves, f_res, band, far):
    # Tuning runs
    with open(os.path.join(HERE, 'design_runs.csv'), 'w') as file:
        file.write('run,L_mm,feed_mm,f_res_GHz,R_ohm,X_ohm,S11_dB\n')
        for run, L, feed, f, R, X, low in rows:
            file.write(f'{run},{L:.2f},{feed:.2f},{f / 1e9:.4f},{R:.1f},{X:.1f},{low:.1f}\n')

    # Match and far field of the final design
    D, eff, gain = far
    with open(os.path.join(HERE, 'design_farfield.csv'), 'w') as file:
        file.write('f_res_GHz,band_low_GHz,band_high_GHz,'
                   'directivity_dBi,efficiency_percent,gain_dBi\n')
        file.write(f'{f_res / 1e9:.4f},{band.min():.3f},{band.max():.3f},'
                   f'{D:.3f},{eff * 100:.2f},{gain:.3f}\n')

    # Graph of every tuning run, with the final one in bold
    plt.figure(figsize=(8, 4.5))
    for (run, L, feed, *_), curve in zip(rows, curves):
        final = run == len(curves)                      # True for the last run
        plt.plot(FREQS / 1e9, curve, lw=2 if final else 1, alpha=1 if final else 0.5,
                 label=f'Run {run}: L {L:.2f}, feed {feed:.2f}')
    plt.axhline(-10, ls='--', c='grey', lw=0.8)         # -10 dB match limit
    plt.axvspan(2.400, 2.4835, color='grey', alpha=0.1, label='ISM band')
    plt.xlabel('Frequency (GHz)')                       # axis labels and title
    plt.ylabel('S11 (dB)')
    plt.title('Patch tuning runs (openEMS)')
    plt.legend(fontsize=8)
    plt.grid(alpha=0.3)
    plt.tight_layout()                                  # trim the margins
    plt.savefig(os.path.join(HERE, 'design_s11.png'), dpi=150)
    if matplotlib.get_backend().lower() != 'agg':       # show it if a screen is available
        plt.show()


def main():
    # Stage 1: starting dimensions
    W, L, feed, L_eff = design_formulas()
    mhz_per_mm = F_TARGET / L_eff / 1e6                 # resonance shift per mm of L

    # Stage 2: simulate, correct and repeat until both limits are met
    rows, curves = [], []                               # table rows and S11 curves
    for run in range(1, MAX_RUNS + 1):
        s11, dip, _ = simulate(L, W, feed, f'run{run}')
        rows.append([run, L, feed, *dip])
        curves.append(s11)
        new = next_step(L, feed, dip[0], dip[1], mhz_per_mm)
        if new == (L, feed):                            # nothing left to correct
            break
        L, feed = new                                   # values for the next run
    else:
        raise SystemExit('No match within MAX_RUNS: check the tuning rules.')

    # Stage 3: repeat the final design on a finer mesh
    _, dip_fine, _ = simulate(L, W, feed, 'fine', cells=CELLS_FINE)
    rows.append(['fine', L, feed, *dip_fine])

    # Stage 4: far field of the final design at its resonance
    _, _, far = simulate(L, W, feed, 'farfield', far_field_at=dip[0])

    # Save everything and show the final design
    band = FREQS[s11 < -10] / 1e9                       # frequencies matched below -10 dB
    save_results(rows, curves, dip[0], band, far)
    print(f'\nFinal design: L {L:.1f} mm, W {W:.1f} mm, feed {feed:.1f} mm from centre')


if __name__ == '__main__':
    main()
