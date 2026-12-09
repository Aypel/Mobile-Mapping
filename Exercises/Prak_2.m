% Aufgabe 7.1.2 KOORDINATENSYSTEMEN (WOCHE 2) 
% 7.1.2.1 ARBEITEN MIT KOORDINATENTRANSFORMATIONEN 

%% Koordinatensystem K1
angles1 = [0, 0, 0];
R1 = eul2rotm(angles1);
t1 = [0, 0, 0];

% Kamera-Pose (Orientation & Location nach Aufgabenstellung)
orientation_k1 = R1'; 
location_k1    = R1' * -t1';

% Homogene Transformationsmatrix (Welt -> Kamera)
T_rotation1    = rotm2tform(R1);
T_translation1 = trvec2tform(t1);
T1 = T_translation1 * T_rotation1;

%% Koordinatensystem K2
angles2 = [0, pi/2, 0]; % 90 Grad um Y
R2 = eul2rotm(angles2);
t2 = [0, 0, 5];         % 5 m Verschiebung entlang Z

orientation_k2 = R2'; 
location_k2    = R2' * -t2';

T_rotation2    = rotm2tform(R2);
T_translation2 = trvec2tform(t2);
T2 = T_translation2 * T_rotation2;

%% Koordinatensystem K3
angles3 = [0, -pi/2, 0]; % -90 Grad um Y 
R3 = eul2rotm(angles3);
t3 = [5, 0, 0];          % 5 m Verschiebung entlang X

orientation_k3 = R3'; 
location_k3    = -R3' * t3';

T_rotation3    = rotm2tform(R3);
T_translation3 = trvec2tform(t3);
T3 = T_translation3 * T_rotation3;

%% Visualisierung
figure;
hold on;
grid on;
axis equal;
view(3);

plotCamera('Orientation', orientation_k1', 'Location', location_k1, 'Size', 0.5, 'Label', 'K1');
plotCamera('Orientation', orientation_k2', 'Location', location_k2, 'Size', 0.5, 'Label', 'K2');
plotCamera('Orientation', orientation_k3', 'Location', location_k3, 'Size', 0.5, 'Label', 'K3');

xlim([-10 10]);
ylim([-10 10]);
zlim([-10 10]);
xlabel('X'); ylabel('Y'); zlabel('Z');


%% Transformation T23 (K2 -> Welt -> K3)
T23 = inv(T3) * T2;

t23 = tform2trvec(T23);
disp('Translation von K2 nach K3:');
disp(t23);

angles23 = tform2eul(T23);
disp('Eulerwinkel (in Grad) von K2 nach K3:');
disp(rad2deg(angles23));