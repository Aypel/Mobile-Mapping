% Aufgabe: 7.1.7 EPIPOLARGEOMETRIE – F UND E MATRIX
% Aufgabe: 7.1.7.1 KAMERAS IN EPIPOLARGEOMETRIE 
% Weltkoordinatensystem W

T_W = [0, 0, 0];
R_W = eye(3);
orientation_W = R_W;
location_W = T_W';
figure;
hold on;
plotCamera('Location', location_W, ...
           'Orientation', orientation_W', ...
           'Size', 0.2, ...
           'Color', 'black', ...
           'Label', 'World', ...
           'AxesVisible', true);

% Kamera K1 definieren
% Translation
T_K1 = [-0.5, 0, 1];
Translation_K1 = trvec2tform(T_K1);
% Rotation
angels_K1 = [0, 0.4, 0.1];
Rotation_K1 = eul2tform(angels_K1);
% Rotationsmatrix extrahieren
R_K1 = Rotation_K1(1:3,1:3);
% Location und Orientation
orientation_K1 = R_K1;
location_K1 = T_K1';
% Kamera K1 darstellen
plotCamera('Location', location_K1, ...
           'Orientation', orientation_K1', ...
           'Size', 0.2, ...
           'Color', 'red', ...
           'Label', 'K1', ...
           'AxesVisible', true);

% Kamera K2 definieren
% Translation
T_K2 = [0.5, 0, 1];
Translation_K2 = trvec2tform(T_K2);
% Rotation
angels_K2 = [0, -0.4, -0.1];
Rotation_K2 = eul2tform(angels_K2);
% Rotationsmatrix extrahieren
R_K2 = Rotation_K2(1:3,1:3);
% Location und Orientation
orientation_K2 = R_K2;
location_K2 = T_K2';

% Kamera K2 darstellen
plotCamera('Location', location_K2, ...
           'Orientation', orientation_K2', ...
           'Size', 0.2, ...
           'Color', 'blue', ...
           'Label', 'K2', ...
           'AxesVisible', true);

% Homogene Transformation von K1 nach Welt
T_W_K1 = Translation_K1 * Rotation_K1;
% Homogene Transformation von K2 nach Welt
T_W_K2 = Translation_K2 * Rotation_K2;
% Transformation zwischen K1 und K2
T_K1_K2 = inv(T_W_K1) * T_W_K2;

% Visualisierung des Raumes
grid on;
axis equal;
view(3);
xlim([-3 3]);
ylim([-3 3]);
zlim([0 4]);
xlabel('X');
ylabel('Y');
zlabel('Z');

% Bildgröße [Höhe Breite]
imageSize = [700, 1000];
% Interne Kameraparameter für beide Kameras
intrinsics = cameraIntrinsics( ...
    [700, 700], ...
    [500, 350], ...
    imageSize);
% Kameras definieren
cam1 = intrinsics;
cam2 = intrinsics;
%% Strahlen berechnen und darstellen
% Optische Achsen
d_cam1 = [0; 0; 1];
d_cam2 = [0; 0; 1];
% Optische Achsen ins Weltkoordinatensystem transformieren
d_W_cam1 = orientation_K1 * d_cam1;
d_W_cam2 = orientation_K2 * d_cam2;
% Sichtstrahlen von cam2 definieren
d1 = [0.1; 0.5; 1];
d2 = [-0.3; 0.5; 1];
d3 = [0.1; -0.5; 1];
% Sichtstrahlen ins Weltkoordinatensystem transformieren
d1_W = orientation_K2 * d1;
d2_W = orientation_K2 * d2;
d3_W = orientation_K2 * d3;
% Länge der dargestellten Strahlen
L = 3;
% Optische Achse cam1 darstellen
quiver3(location_K1(1), location_K1(2), location_K1(3), ...
        L*d_W_cam1(1), L*d_W_cam1(2), L*d_W_cam1(3), ...
        'Color', 'red', 'LineWidth', 2);
% Optische Achse cam2 darstellen
quiver3(location_K2(1), location_K2(2), location_K2(3), ...
        L*d_W_cam2(1), L*d_W_cam2(2), L*d_W_cam2(3), ...
        'Color', 'blue', 'LineWidth', 2);
% Drei Sichtstrahlen von cam2 darstellen
quiver3(location_K2(1), location_K2(2), location_K2(3), ...
        L*d1_W(1), L*d1_W(2), L*d1_W(3), ...
        'Color', 'green', 'LineWidth', 1.5);
quiver3(location_K2(1), location_K2(2), location_K2(3), ...
        L*d2_W(1), L*d2_W(2), L*d2_W(3), ...
        'Color', 'green', 'LineWidth', 1.5);
quiver3(location_K2(1), location_K2(2), location_K2(3), ...
        L*d3_W(1), L*d3_W(2), L*d3_W(3), ...
        'Color', 'green', 'LineWidth', 1.5);

function pixel = World2Pixel(P_W, R, T, fx, fy, cx, cy)

    % Transformation Welt -> Kamera K1
    P_K = R * (P_W(:) + T(:));

    % Perspektivische Projektion
    x = P_K(1) / P_K(3);
    y = P_K(2) / P_K(3);

    % Transformation in Pixelkoordinaten
    u = fx * x + cx;
    v = fy * y + cy;

    pixel = [u; v];

end

%% Sichtstrahlen in Kamera cam1 projizieren

% Kamerazentrum von K2 im Weltkoordinatensystem
C2 = T_K2';

% Kamerazentrum von K1
C1 = T_K1';

% Richtungsvektoren der drei Sichtstrahlen
rayons = [ 0.1,  0.5, 1;
            -0.3,  0.5, 1;
             0.1, -0.5, 1];

% Plot vorbereiten
figure;
hold on;
grid on;

title('Projektion der Sichtstrahlen in cam1');
xlabel('u [Pixel]');
ylabel('v [Pixel]');

% Epipol berechnen: Projektion des Kamerazentrums von K2
epipol = World2Pixel(C2, R_K1, C1, 700, 700, 500, 350);

% Epipol darstellen
plot(epipol(1), epipol(2), 'ro', ...
     'MarkerSize', 10, 'LineWidth', 2);

% Drei Sichtstrahlen projizieren
for i = 1:3

    % Richtung des Strahls in K2
    d = rayons(i,:)';

    % Richtung ins Weltkoordinatensystem
    d_W = R_K2 * d;

    % Punkte entlang des Strahls im Weltkoordinatensystem
    P_W1 = C2 + 3 * d_W;
    P_W2 = C2 + 6 * d_W;

    % Projektion in cam1
    pixel1 = World2Pixel(P_W1, R_K1, C1, 700, 700, 500, 350);
    pixel2 = World2Pixel(P_W2, R_K1, C1, 700, 700, 500, 350);

    % Projizierte Strahlen darstellen
    % Schneiden sich in Epipol
    plot([epipol(1), pixel1(1), pixel2(1)], ...
         [epipol(2), pixel1(2), pixel2(2)], ...
         'LineWidth', 1.5);

end

legend('Epipol', 'Sichtstrahlen');
axis equal;

T_K1_K2 = inv(T_W_K1) * T_W_K2;

%% Rotation und Translation zwischen K1 und K2
% Rotation von K1 nach K2
R = T_K1_K2(1:3,1:3);
B = T_K1_K2(1:3,4);

%% Essential-Matrix E berechnen

S = [0, -B(3),  B(2);
      B(3),    0, -B(1);
     -B(2),  B(1),    0];

E = S * R;
disp('Essential-Matrix E:');
disp(E);

%% Fundamental-Matrix F berechnen
% Ein P, da beide Kameras die gleichen Parameter benutzen
P = [700,   0, 500;
       0, 700, 350;
       0,   0,   1];

F = inv(P') * E * inv(P);

disp('Fundamental-Matrix F:');
disp(F);


%% Epipolar Constraint überprüfen

% Drei Sichtstrahlen als Spalten zusammenfassen
rayons = [d1, d2, d3];

lambda = 2; % Beliebige Entfernung entlang des Strahls

for i = 1:3

    % Richtungsvektor des Strahls im Kamerakoordinatensystem K2
    d_i = rayons(:, i);

    % 1. Pixelkoordinaten in Kamera K2
    p_R = P * d_i;

    % 2. Zugehörigen 3D-Punkt im Weltkoordinatensystem berechnen
    P_K2_hom = [lambda * d_i; 1];
    P_W_hom = T_W_K2 * P_K2_hom;

    % 3. 3D-Punkt in Kamera K1 transformieren
    P_K1_hom = inv(T_W_K1) * P_W_hom;

    % Perspektivische Projektion
    p_L_norm = P_K1_hom(1:3) / P_K1_hom(3);
    p_L = P * p_L_norm;

    % 4. Epipolar Constraint überprüfen
    epipolar_error = p_L' * F * p_R;

    fprintf('Strahl %d: p_L^T * F * p_R = %e\n', ...
            i, epipolar_error);

end