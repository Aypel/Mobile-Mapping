% 7.1.6.1 AUFGABE (EXTRACT AND MATCH FEATURE) 
%% Bilder laden, markante Punkte extrahieren
eiffel_1 = imread('img\eifel\eiffel2-1.jpg');
eiffel_2 = imread('img\eifel\eiffel2-2.jpg');

eifel_1_grey = rgb2gray(eiffel_1);
eifel_2_grey = rgb2gray(eiffel_2);

corner_points_e_1 = detectHarrisFeatures(eifel_1_grey);
corner_points_e_2 = detectHarrisFeatures(eifel_2_grey);

%% 1. Bild 1 mit allen Punkten plotten
figure;
imshow(eiffel_1);
hold on;
plot(corner_points_e_1);
title("Bild 1: Alle markanten Punkte");

%% 2. Bild 2 mit allen Punkten plotten
figure;
imshow(eiffel_2);
hold on;
plot(corner_points_e_2);
title("Bild 2: Alle markanten Punkte");

%% 3. Bild 1 mit den 20 stärksten Punkten
strongest_e_1 = corner_points_e_1.selectStrongest(20);
strongest_e_2 = corner_points_e_2.selectStrongest(20);

figure;
imshow(eiffel_1);
hold on;
plot(strongest_e_1);
title("Bild 1: Top 20 Punkte");

%% 4. Bild 2 mit den 20 stärksten Punkten
figure;
imshow(eiffel_2);
hold on;
plot(strongest_e_2);
title("Bild 2: Top 20 Punkte");

%% markante Punkte mit detectSURFFeatures extrahieren
surf_points_e1 = detectSURFFeatures(eifel_1_grey);
surf_points_e2 = detectSURFFeatures(eifel_2_grey);

strongest_surf_e1 = surf_points_e1.selectStrongest(200);
strongest_surf_e2 = surf_points_e2.selectStrongest(200);

[featuresE1, valid_points_e1] = extractFeatures(eifel_1_grey, strongest_surf_e1);
[featuresE2, valid_points_e2] = extractFeatures(eifel_2_grey, strongest_surf_e2);

%% Bild 1 mit features darstellen
figure;
imshow(eiffel_1);
hold on;
plot(valid_points_e1);
title("Bild 1: SURF-Features");

%% Bild 2 mit Features darstellen
figure;
imshow(eiffel_2);
hold on;
plot(valid_points_e2);
title("Bild 2: SURF-Features");

%% Punktkorrespondenzen zwischen Bildern suchen
point_correspondences = matchFeatures(featuresE1, featuresE2);
% Gematchte Punkte zuordnen
matched_points_e1 = valid_points_e1(point_correspondences(:, 1));
matched_points_e2 = valid_points_e2(point_correspondences(:, 2));

figure;
showMatchedFeatures(eiffel_1, eiffel_2, matched_points_e1, matched_points_e2, ...
    'montage');
title("Gematchte SURF-Punktkorrespondenzen");

%% Sichern der Aufnahmestandpunkte und korrespondierenden Punkte
vSet = imageviewset;
R_dummy = eye(3);
t_dummy = [0, 0, 0];

vSet = addView(vSet, 1, rigidtform3d(R_dummy, t_dummy), 'Points', valid_points_e1);
vSet = addView(vSet, 2, rigidtform3d(R_dummy, t_dummy), 'Points', valid_points_e2);

vSet = addConnection(vSet, 1, 2, 'Matches', point_correspondences);