%7.1.5.1 AUFGABE (DISPARITÄTSBILD UND 3D REKONSTRUKTION) 

%% Bilder laden und in Grauwertbilder umwandlen
imgL = imread('img/scene/scene_l.jpg');
imgR = imread('img/scene/scene_r.jpg');

imgL_grey = im2gray(imgL);
imgR_grey = im2gray(imgR);
%% Bilder überlagert visualisieren
I_anaglyph_default = stereoAnaglyph(imgL_grey,imgR_grey);
I_anaglyph_block = stereoAnaglyph(imgL_grey, imgR_grey);
% Bild im Figure-Fenster anzeigen
figure;
imshow(I_anaglyph_default);
title('Stereo Anaglyph');
%% Disparität berechnen
% Mit default Paramtern
disparity_default = disparity(imgL_grey, imgR_grey);
disparity_block = disparity(imgL_grey, imgR_grey, 'Method', 'BlockMatching');


%% Vergleich der Disparitätsmethoden
figure;
subplot(1, 2, 1);
imshow(disparity_default, [0 64]);
title('Standard (SemiFGlobal)');
colorbar;

subplot(1, 2, 2);
imshow(disparity_block, [0 64]);
title('Block Matching');
colorbar;

%% Berechnung der 3D Punktewolke

f_pix = 0.08 * 2000; % Brennweite, Einheit in Pixel, von Aufgabenstellung
dB_pix = 0.4 * 2000;  % Basisabstand, Einheit in Pixel, von Aufgabenstellung
[disp_img_height, disp_img_width] = size(disparity_default);

% Bildmittelpunkt
center_x = disp_img_width / 2;
center_y = disp_img_height / 2;

% Erzeugung eines Pixel-Gitters
[X_grid, Y_grid] = meshgrid(1:disp_img_width, 1:disp_img_height);

% Jedes Pixel um Bildmittelpunkt verschieben, damit die Rechnung nach
% Skript funktioniert
x_c = X_grid - center_x;
y_c = Y_grid - center_y;

% Z berechnen: Skript: 4.2.2, Formel (80)
Z = (f_pix * dB_pix) ./ disparity_default;
% X und Y mithilfe von Z berechnen: 4.2.2. (82)
X = (x_c .* Z) ./ f_pix;
Y = (y_c .* Z) ./ f_pix;

% Fehlerhaften Punkte filtern
% Nur positive Disparitäten, positive Tiefen und endliche Werte
validMask = (disparity_default > 0) & (Z > 0);
X(~validMask) = NaN;
Y(~validMask) = NaN;
Z(~validMask) = NaN;
% Punktewolke erstellen
points3D = [X(validMask), Y(validMask), Z(validMask)];
ptCloud = pointCloud(points3D);
figure;
pcshow(ptCloud);
title('3D-Punktewolke');
xlabel('X'); ylabel('Y'); zlabel('Z');