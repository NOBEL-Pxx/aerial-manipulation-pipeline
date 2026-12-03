import numpy as np
z = np.load(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\wm_pipeline\gui_demo_4006\wm_panel.npz")
print("fir_r2=%.4f rho=%.3f prior_r2=%.3f corr_r2=%.3f" % (z["fir_r2"], z["rho"], z["prior_r2"], z["corr_r2"]))
