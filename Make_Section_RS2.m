T_File = readtable("G:\.shortcut-targets-by-id\10FEEj_vsBqRTtbri0lYdKG3b7J2fnwUj\RESONANCE - Interreg-Italia-Croatia\Case-Studies\Havishe\GIS\Profile.csv", 'delimiter', ',');

%%
x = T_File.x;
y = T_File.y;
z = T_File.DEM_1m_376;

x = x - min(x);
y = y - min(y);


%%
% Calculate the angle of rotation (in degrees)
% Assuming the angle is given or calculated based on the line's slope
%angle = atan2(y(end) - y(1), x(end) - x(1)); % Angle in radians
angle = atan2(y(1) - y(end), x(1) - x(end)); 
angle_deg = rad2deg(angle); % Convert to degrees

% Create the rotation matrix for rotation about the origin
R = [cos(-angle), -sin(-angle); 
     sin(-angle), cos(-angle)];

% Rotate the points
rotated_points = (R * [x'; y'])'; % Apply rotation

% Extract rotated x and y coordinates
rotated_x = rotated_points(:, 1);
rotated_y = rotated_points(:, 2);

% Plot original and rotated points
figure;
plot(x, y, 'ro-', 'DisplayName', 'Original Line');
hold on;
plot(rotated_x, rotated_y, 'b*-', 'DisplayName', 'Rotated Line');
legend;
xlabel('X-axis');
ylabel('Y-axis');
title('Rotation of Line to Align with X-axis');
axis equal;
grid on;

%%
% Create the rotation matrix fo a 180-degree rotation about the Y-axis
R = [cosd(180), 0, sind(180); 
     0, 1, 0; 
     -sind(180), 0, cosd(180)];

% Convert 2D points to 3D by adding a z-coordinate of 0
points = [rotated_x, rotated_y, z]; 

% Rotate the points
rotated_points = (R * points')'; % Apply rotation

% Extract rotated x, y, and z coordinates
rotated_x_f = rotated_points(:, 1);
rotated_y_f = rotated_points(:, 2);

% Plot original and rotated points
figure;
plot3(x, y, zeros(size(x)), 'ro-', 'DisplayName', 'Original Line');
hold on;
plot3(rotated_x_f, rotated_y_f, z, 'b*-', 'DisplayName', 'Rotated Line');
legend;
xlabel('X-axis');
ylabel('Y-axis');
zlabel('Z-axis');
title('Rotation of Line by 180 Degrees around Y-axis');
axis equal;
grid on;
%%
rotated_x_f = flip(rotated_x_f);
%%
rotated_x_f = [rotated_x_f;rotated_x_f(end);rotated_x_f(1);rotated_x_f(1)];
z = [z;min(z)-50;min(z)-50;z(1)];

%%
T = [rotated_x_f+max(rotated_x),z];
writematrix(T,"G:\.shortcut-targets-by-id\10FEEj_vsBqRTtbri0lYdKG3b7J2fnwUj\RESONANCE - Interreg-Italia-Croatia\Case-Studies\Havishe\GIS\Profile_RS2.csv",'Delimiter',' ')

%%
figure()
plot(rotated_x_f+max(rotated_x),z)
axis equal