# Paper figures and numbers

Regenerates every data figure and every number of the conference paper
(`../../paper/`) from the C code (`sapf_rc.c` via `../sapf_sim`) and the
independent switched reference model (`../reference_switched.py`).

```
cd pll_rc_sapf/pc_sim && make sapf_sim
python3 paper/paper_figures.py <out_dir> [data_dir]
```

* `rc_model.py`: discrete model of the current loop (plant G(z), RC C(z),
  sensitivity S(z), stability index), used for Fig. 4.
* `paper_figures.py`: runs the simulations (about 3 min, mostly the reference
  model), writes `fig_frequency.pdf`, `fig_slx_c_vdc.pdf`, `fig_slx_c_im.pdf`,
  `fig_tuned.pdf`, `fig_tracking.pdf`, and prints the values of Tables III–V,
  the load-step figures and the ablation of Table IV.

Plots: Liberation Sans 8 pt, IEEE column (3.45 in) and page (7.16 in) widths.
