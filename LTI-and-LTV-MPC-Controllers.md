The focus of this page is on describing the LTI and LTV MPC controllers. Please see [this wiki post](https://github.com/djhanove/autorally/wiki/Vehicle-Dynamics-and-Tire-Model) on the vehicle dynamics and tire models used for state propagation and system matrices.

# CVXGEN
To generate the solvers for the LTI and LTV controllers, we use [CVXGEN](https://cvxgen.com/docs/index.html) - a small to medium sized QP optimization framework. CVXGEN provides a nice GUI where a user can define his/her optimization problem and generate a solver specific to that problem. The generated C code can easily be included in any C++ project and the interface to the solver is straightforward. Simply populate the proper system matrices, constraints, and target values, then call the solve method!
In our example, we linearize the RWD bicycle model via perturbance and populate the state, control, and disturbance matrices accordingly. 

# LTI-MPC
The CVXGEN problem definition for a Linear Time Invariant System specific to our bicycle model is as follows:

```
dimensions
  nx = 8
  nu = 2
  N = 12 # Horizon
end

parameters
  A (nx, nx)
  B (nx, nu)
  d (nx)
  Q (nx,nx) psd
  QT (nx,nx) psd #Terminal Cost
  R (nu,nu) psd
  x[0] (nx) # Initial State
  target (nx) # Target state
  xmin (nx)
  half_road_width nonnegative
  umax (nu) nonnegative
end

variables
  x[t] (nx), t = 1..N+1 # State
  u[t] (nu), t = 0..N # Input
end

minimize
  sum[t=0..N](quad((x[t]-target), Q) + quad(u[t], R )) + quad((x[N+1]-target), QT)
subject to
  x[t+1] == A*x[t] + B*u[t] + d, t=0..N
  -half_road_width <= x[t][7] <= half_road_width, t=1..N+1
  abs(u[t]) <= umax, t=0..N
end​​​​​
```
For LTI, we linearize the system about the initial position, and use these system dynamics throughout the entirety of the prediction horizon.

# LTV-MPC
The CVXGEN problem definition for a Linear Time Varying System specific to our bicycle model is as follows:
```
dimensions
  nx = 8
  nu = 2
  N = 12 # Horizon
end

parameters
  A[t](nx, nx),t=0..N
  B[t](nx, nu),t=0..N
  d[t](nx),t=0..N
  Q (nx,nx) psd
  QT (nx,nx) psd #Terminal Cost
  R (nu,nu) psd
  x[0] (nx) # Initial State
  target (nx) # Target state
  xmin (nx)
  half_road_width nonnegative
  umax (nu) nonnegative
end

variables
  x[t] (nx), t = 1..N+1 # State
  u[t] (nu), t = 0..N # Input
end

minimize
  sum[t=0..N](quad((x[t]-target), Q) + quad(u[t], R )) + quad((x[N+1]-target), QT)
subject to
  x[t+1] == A[t]*x[t] + B[t]*u[t] + d[t], t=0..N
  -half_road_width <= x[t][7] <= half_road_width, t=1..N+1
  abs(u[t]) <= umax, t=0..N
end
```
For LTV, we re-linearize the system matrices for each state in the prediction horizon. 
