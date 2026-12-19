A ROS-based simulation for UAV conflict detection and resolution that combines:

Trajectory prediction – A physics-informed Transfomer model with Monte Carlo (MC) Dropout to forecast intruder trajectories with uncertainty

Behavior planning – Behavior Trees (BT) synthesized at runtime from an action bank

Risk assessment – Probabilistic Risk Assessment (PRA) that combines the predicted uncertainty of intruder with encounter geometry of ownship to assess risk levels

Trajectory optimization – Nonlinear Model Predictive Control (NMPC) with risk-aware cost and constraints to generate safe trajectories
