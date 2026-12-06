from pathlib import Path
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).parent/'results';d=pd.read_csv(p/'summary.csv')
order=['fixed_circle','cover_circles','distance_nominal','distance_robust','distance_cover_robust'];labels=['A0 Fixed radius','A1 Enclosing circles','A2 Distance nominal','A3 Distance robust','A4 Distance cover robust'];sc=['original_circle','small_circle','large_circle','wall','box','mixed'];x=d.pivot(index='scene',columns='method',values='accepted_states').loc[sc,order]/416*100;x.columns=labels;x.index=['Original cylinder','Small cylinder','Large cylinder','Wall','Box','Mixed'];ax=x.plot.bar(figsize=(11,5.5),width=.82);ax.set_ylabel('States with checked one-step action [%]');ax.set_xlabel('');ax.set_ylim(0,105);ax.legend(ncol=2,fontsize=9);ax.tick_params(axis='x',rotation=18);ax.grid(axis='y',alpha=.25);ax.set_title('Geometry ablation | 416 initial states per geometry');plt.tight_layout();plt.savefig(p/'feasibility_comparison.png',dpi=180);plt.close()
s=d.groupby('method').sum(numeric_only=True).loc[order];a=pd.DataFrame({'Nominal geometry':100*s.unsafe_selected/s.accepted_states,'Perturbed geometry/position':100*s.stress_unsafe_selected/s.stress_selected});a.index=labels;ax=a.plot.bar(figsize=(10,5),width=.65);ax.set_ylabel('Selected actions with sampled envelope breach [%]');ax.set_xlabel('');ax.set_title('Envelope breaches among accepted actions');ax.tick_params(axis='x',rotation=15);ax.grid(axis='y',alpha=.25);plt.tight_layout();plt.savefig(p/'safety_comparison.png',dpi=180);plt.close()
