The focus of this page is to provide the user of this fork with information on the underlying vehicle dynamics and tire models used for MPC. Please see the VehDyn.h/cpp files for the code implementation of these models. 

# Vehicle Dynamics
A nonlinear bicycle model is used to represent the vehicle dynamics of the AutoRally platform. In this case, we are looking at a system with 8 vehicle states and 2 control inputs seen below. 

![StatesAndControl](https://user-images.githubusercontent.com/32501088/80657905-d7299780-8a52-11ea-83cb-da4497464dc2.png)

Where V_x, V_y and psi_dot are vehicle longitudinal velocity, lateral velocity, and yaw rate respectively. The front and rear wheel angular velocities are omega_F and omega_R. e_psi and e_y are the errors in heading and lateral position relative to the centerline of the race track. S is known as the station distance traveled along the centerline. Finally, the control command consists of the steering angle, delta, and the rear-wheel drive/brake torque, T. 

We can represent the dynamics of the RWD bicycle model via the following relationships: 

![bikemodel](https://user-images.githubusercontent.com/32501088/80657899-d42ea700-8a52-11ea-8dca-750113623fba.png)

Where f_i_j is a force component calculated via the Pacejka Magic Formula (i = Front or Rear, j = longitudinal (x) or lateral (y)), m is the vehicle mass, I_z is the moment of inertia of the vehicle about the Z axis at the CG, beta is the vehicle side slip angle, I_w_i is the rolling moment of inertia of the wheel, rho is the curvature of the track, and r_i is the wheel radius in meters (unfortunately GitHub doesn't support LaTex syntax, sorry!)

# Pacejka's Magic Formula
In order to quantify the tire forces, Pacejka's Magic Formula is used for quick computation and satisfactory estimation. The slip ratio and slip angle can be quantified as follows: 

![slipangleslipratio](https://user-images.githubusercontent.com/32501088/80658560-700ce280-8a54-11ea-99f4-729a0e8a247f.png)

with:

![vel](https://user-images.githubusercontent.com/32501088/80658679-c7ab4e00-8a54-11ea-81ab-8379a48555c7.png)

Next, take the magnitude of the resultant slip vector via taking the root of the sum of the squares of the individual slip components for each tire. 

To calculate the friction coefficient, we use the reduced Magic Formula and extract tire parameters for an RC car: 

![MF](https://user-images.githubusercontent.com/32501088/80658968-997a3e00-8a55-11ea-8878-b330b3252352.png)

Where B, C, D, and E are the stiffness, shape, peak, and curvature factors of the tire. S_E = s_i - S_H, S_H is the horizontal shift and S_V is the vertical shift. 




