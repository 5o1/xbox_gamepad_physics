"""Plot saved traces, without rerunning physics."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
fig, axes = plt.subplots(1, 2, figsize=(11, 4), layout='constrained')
for mode, label in [('passive_spring', 'Native passive spring'),
                    ('matched_actuator', 'Affine actuator, matched damping'),
                    ('legacy_actuator', 'Existing affine actuator + passive damping')]:
    for ax, limit in zip(axes, ['native_default', 'explicit_stiff']):
        path = root/'results'/f'{mode}_Newton_{limit}_dt0.00025.csv'
        rows = list(csv.DictReader(path.open()))
        ax.plot([float(r['force_N']) for r in rows],
                [float(r['signal']) for r in rows], label=label, linewidth=1.3)
        ax.set_xlabel('Applied axial force (N)')
        ax.set_ylabel('Raw travel signal q / 0.4 mm')
        ax.axvspan(7.03, 7.77, alpha=.10, color='green')
        ax.axhline(0, linewidth=.6, color='gray')
        ax.axhline(1, linewidth=.6, color='gray')
        ax.grid(alpha=.2)
axes[0].set_title('Native default soft stops: out of range')
axes[1].set_title('Explicit stiff stops: threshold behavior')
axes[1].set_xlim(6.8, 8.4)
axes[1].set_ylim(-.03, 1.04)
axes[1].legend(fontsize=7, loc='lower right')
fig.suptitle('MuJoCo fork 3.16.0+concon.sdf3689.2 | discrete, dt=0.25 ms, Newton')
fig.savefig(root/'results'/'force_travel.png', dpi=180)
