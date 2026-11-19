"""Backend-neutral q(t) and force-travel comparison figures (lazy plotting)."""
from pathlib import Path

def compare(traces, btn, output, title=''):
    """traces: mapping label -> trace, including both reference models."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    fig,ax=plt.subplots(1,2,figsize=(11,4))
    for label,tr in traces.items():
        ax[0].plot(tr['t'],tr['q']/btn.T,label=label,lw=1)
        ax[1].plot(tr['q']/btn.T,tr['P_meas']/btn.Fp,label=label,lw=1)
    ax[0].set(xlabel='Step start time (s)',ylabel='Raw q/T')
    ax[1].set(xlabel='Raw q/T',ylabel='Measured generalized load / Fp')
    for a in ax:a.grid(alpha=.25);a.legend(fontsize=7)
    fig.suptitle(title or btn.name);fig.tight_layout();fig.savefig(output,dpi=160);plt.close(fig)
    return output

plot_comparison=compare
