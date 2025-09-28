clc
clear
%This part of the code is the pitch disturbance part, the flight is
%initially flying at level steady flight at an altitude of 10,000m a
%disturbance is provided to 


%Aircraft Parameters
w = 78000*9.81; %weight
m = 78000 %mass
s = 120; %wing area
p0 = 0.9; %density
Lft = w; %initial lift
e = 0.95; %span effeciency factor
AR = 7; %aspect ratio
a0 = 1; %airfoil lift slope
k = 1/(pi*e*AR); 
a = a0/(1+a0*k) %wing lift slope
alpha0 = 0.1; %alpha at zero pitch angle (degreees)
alpha = alpha0;
cl = a*(alpha + 0.286); %initial cL
v_w = 20; %wind speed
cd0 = 0.02;

%defining initial velocity parameters
vx = (2*w/(p0*s*cl))^0.5 + v_w; 
vy =0;
rx = 0;
ry = 10000
vt = (vx^2 + vy^2)^(0.5);


Drg = 0.5*p0*vt^2*(cd0 + k*cl^2)*s %inital drag


%initializing vectors
dt = 0.01;
vx_vector = [vx];
vy_vector = [vy];
rx_vector = [rx];
ry_vector = [ry];
vt_vector = [vt];


Th = Drg;
tf = 10;

time_array = 0:dt:tf;
for t=0:dt:tf-dt
    theta = -0.5*t;  % func theta  we define the perturbance in this line --- in our case theta varies linearly as a function of time
    
    alpha = theta - rad2deg(atan2(vy,vx));
    %alpha = theta - pitch

    cl = a*(alpha + 0.286);
    if(cl>1.383)
        cl = 1.383; %cl_max
    end

    cd = (cd0 + k*cl^2);
    vt = (vx^2 + vy^2)^0.5;
    Lft = 0.5*p0*vt^2*(cl)*s;
    Drg = 0.5*p0*vt^2*(cd0 + k*cl^2)*s;

    r_x = vx*dt + rx;
    r_y = vy*dt + ry;

    rx_vector = [rx_vector, r_x];
    ry_vector = [ry_vector, r_y];
    
    %iterate over vx and vy
    v_x = vx + (Th*cosd(theta) - Lft*sind(theta) - Drg*cosd(theta))*dt/m;
    v_y = vy + (Th*sind(theta) + Lft*cosd(theta) - Drg*sind(theta)-w)*dt/m;
    v_t = (v_x^2 + v_y^2)^0.5;

    vx_vector = [vx_vector, v_x];
    vy_vector = [vy_vector, v_y];
    vt_vector = [vt_vector, v_t];

    
    rx = r_x; 
    ry = r_y; 
    vx = v_x; 
    vy = v_y; 
    vt = v_t;

   

    
end

%disp(ry_vector)
plot(time_array,ry_vector)
