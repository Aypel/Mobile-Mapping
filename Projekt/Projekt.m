% Teil 1: 7.2.2
%% Schritt 0: Initialisierung

% Bilder laden
image_data_L = imageDatastore('./img/left');

% Kameraparameter
K = [615 0 320; 0 615 240; 0 0 1]';

camera_params = cameraParameters('IntrinsicMatrix', K);

% Lade Trajektorie
load('vSet_real.mat', 'vSet_real');
views_real = vSet_real.Views;

% Anzahl der Bilder
numImages = numel(image_data_L.Files);

% ViewSet initialisieren
vSet = viewSet;

% VideoPlayer initialisieren
videoPlayer = vision.VideoPlayer('Name', 'Image Sequence');

%% Schritt 1: Referenzbild

% Erstes Bild laden
img1 = readimage(image_data_L, 1);

% Bild entzerren
img1 = undistortImage(img1, camera_params);

% In Graustufen umwandeln
img1Gray = im2gray(img1);

% SURF-Features erkennen
points1 = detectSURFFeatures(img1Gray);

% Feature-Deskriptoren extrahieren
[features1, validPoints1] = extractFeatures(img1Gray, points1);

% Erstes Bild zum ViewSet hinzufügen
vSet = addView(vSet, 1, ...
    'Points', validPoints1, ...
    'Orientation', eye(3), ...
    'Location', [0 0 0]);


%% Schritt 2: Feature Matching
matches = cell(numImages, 1);
% Für später
matchedPoints1_all = cell(numImages, 1);
matchedPoints2_all = cell(numImages, 1);
validPoints_all = cell(numImages, 1);
% Bilder nacheinander verarbeiten
for i = 2:numImages

    % Aktuelles Bild laden und entzerren
    img = readimage(image_data_L, i);
    img = undistortImage(img, camera_params);
    imgGray = im2gray(img);

    % Bild im VideoPlayer anzeigen
    step(videoPlayer, img);

    % SURF-Features vom aktuellen extrahieren
    points = detectSURFFeatures(imgGray);
    [features, validPoints] = extractFeatures(imgGray, points);
    validPoints_all{i} = validPoints;
    % Features mit Referenzbild abgleichen
    indexPairs = matchFeatures(features1, features, 'Unique', true);
    % Matches speichern für später
    matches{i} = indexPairs;
    matchedPoints1 = validPoints1(indexPairs(:,1));
    matchedPoints2 = validPoints(indexPairs(:,2));
    matchedPoints1_all{i} = matchedPoints1;
    matchedPoints2_all{i} = matchedPoints2;
    % Fundamentalmatrix berechnen (Teil 3 / 6)
    [F, inlinersIndex] = estimateFundamentalMatrix(matchedPoints1, matchedPoints2, "Method", "RANSAC");
    % E-Matrix berechnen
    % Essential-Matrix berechnen
    [E, inlierIndexE] = estimateEssentialMatrix(matchedPoints1, matchedPoints2, camera_params);
    % Matches visualisieren
    figure;
    showMatchedFeatures(img1Gray, imgGray, ...
        matchedPoints1, matchedPoints2, 'montage');
    title(['Feature Matching: Bild 1 und Bild ', num2str(i)]);
    % Inlier visualisieren ( Teil 3 / 6)
    figure;
    % Outlier eliminieren
    inlierPoints1 = matchedPoints1(inlinersIndex);
    inlierPoints2 = matchedPoints2(inlinersIndex);
    showMatchedFeatures(img1Gray, imgGray, ...
        inlierPoints1, inlierPoints2, 'montage');
    title(['Inliers: Bild 1 und Bild ', num2str(i)]);
    % ViewSet aktualisieren
    vSet = addView(vSet, i, 'Points', validPoints, ...
        'Orientation', eye(3), 'Location', [0 0 0]);

    vSet = addConnection(vSet, 1, i, 'Matches',  indexPairs(inlinersIndex, :));

    fprintf('Bild %d: %d Matches gefunden\n', ...
        i, size(indexPairs, 1));
    % Prüfen der Eigenschaften der F-Matrix und E-Matrix
    if rank(F) == 2
        disp('Rang der F-Matrix ist 2.')
    end
    if rank(E) == 2
        disp('Rang der E-Matrix ist 2.');
    end
    % Eigenwerte überprüfen
    E_eig = eig(E);
    F_eig = eig(F);
    tol = 1e-10;
    for k = 1:size(F_eig, 1)
        if abs(F_eig(k)) < tol
            fprintf('(F-Matrix) Eigenwert %d ist näherungsweise null.\n', k);
        end
        if abs(E_eig(k)) < tol
            fprintf('(E-Matrix) Eigenwert %d ist näherungsweise null.\n', k);
        end
    end
    % Epipolar Constraint überprüfen
    epipolarError = zeros(matchedPoints1.Count, 1);
    for k = 1:matchedPoints1.Count
        p_L = [matchedPoints1.Location(k,:)'; 1];
        p_R = [matchedPoints2.Location(k,:)'; 1];
    
        epipolarError(k) = abs(p_R' * F * p_L);
    end
    
    % Fehler vergleichen
    mean(epipolarError(inlinersIndex))
    mean(epipolarError(~inlinersIndex))
    % Aus der F-Matrix die E-Matrix bestimmen
    K_intrinsic = camera_params.IntrinsicMatrix';
    E_reconstructed = K_intrinsic' * F * K_intrinsic;
    
    % Rang überprüfen
    if rank(E_reconstructed, 1e-6) == 2
        disp('Rang der rekonstruierten E-Matrix ist 2.');
    end

    % Eigenwerte überprüfen
    E_reconstructed_eig = eig(E_reconstructed);
    tol = 1e-10;
    
    for k = 1:size(E_reconstructed_eig, 1)
        if abs(E_reconstructed_eig(k)) < tol
            fprintf('(Rekonstruierte E-Matrix) Eigenwert %d ist näherungsweise null.\n', k);
        end
    end
    %% Teil 4 / 6 (Pose aus E-Matrix berechnen)
    % Rotation und Translation aus E-Matrix rekonstruieren
    % Inlier der E-Matrix bestimmen
    inlierPoints1_E = matchedPoints1(inlierIndexE);
    inlierPoints2_E = matchedPoints2(inlierIndexE);
    [rotation, translation] = relativeCameraPose(E, camera_params, inlierPoints1_E, inlierPoints2_E);
    % Bei der Zerlegung von der E-Matrix in R und S gibt es 4 Möglichkeiten
    % für eine Lösung (Skript (126)). Davon ist nur eine plausibel für die
    % Kamerapose. Um die plausible Lösung zu bestimmten braucht man die
    % korrespondierenden Punkte, die dann zur Trangulation verwendet
    % werden. Es wird dann geprüft, bei welcher Lösung die rekonstruierten
    % Punkte vor den Kameras liegen

    t1_real = views_real.Location{1};
    ti_real = views_real.Location{i};
    % Differenz der Translationen
    scale = ti_real - t1_real;
    % Translation skalieren
    translation_scaled = translation * norm(scale);

    % Geschätzte Kamerapose im ViewSet aktualisieren
    vSet = updateView(vSet, i, ...
        'Orientation', rotation, ...
        'Location', translation_scaled);
    
    % Relative Transformation und Matches aktualisieren
    vSet = updateConnection(vSet, 1, i, ...
        'Orientation', rotation, ...
        'Location', translation_scaled, ...
        'Matches', indexPairs(inlierIndexE, :));
end

% VideoPlayer schließen
release(videoPlayer);
vSet_est = vSet;
% Geschätzte Trajektorie speichern
save('vSet_est.mat', 'vSet_est');

%% Teil 4 / 6: Geschätzte Trajektorie visualisieren

views_est = vSet_est.Views;

figure;
hold on;
grid on;
axis equal;

for i = 1:numImages

    R = views_est.Orientation{i};
    t = views_est.Location{i};

    plotCamera('Location', t, ...
        'Orientation', R, ...
        'Size', 0.1, ...
        'Color', 'b');

end

xlabel('X');
ylabel('Y');
zlabel('Z');
title('Geschätzte Trajektorie');
view(3);
hold off;

%% Teil 4 / 6: Ground Truth visualisieren

figure;
hold on;
grid on;
axis equal;

for i = 1:numImages

    % Reale Kamerapose laden
    R = views_real.Orientation{i};
    t = views_real.Location{i};

    % Singulärwertzerlegung
    [U, D, V] = svd(R);

    % Rotationsmatrix korrigieren
    R_corrected = U * [1 0 0;
                       0 1 0;
                       0 0 det(U*V')] * V';

    % Durch numerische Ungenauigkeiten oder Schätzfehler können
    % die gegebenen Matrizen von einer gültigen Rotation abweichen.
    % Eine Rotationsmatrix muss orthogonal sein und die
    % Determinante +1 besitzen.

    % Kamera darstellen
    plotCamera('Location', t, ...
        'Orientation', R_corrected, ...
        'Size', 0.1, ...
        'Color', 'r');

end

xlabel('X');
ylabel('Y');
zlabel('Z');
title('Ground Truth Trajektorie');
view(3);
hold off;

% Teil 2: 7.2.3
%% Bilder laden und Daten laden
image_data_L = imageDatastore('./img/left');
image_data_R = imageDatastore('./img/right');
K =  [615 0 320; 0 615 240; 0 0 1]';
camera_params = cameraParameters('IntrinsicMatrix', K);

dispFiles = dir('./img/disp/*.jpg');

% Parameter
B = 1;       % Basisabstand
zlimit = 15;   % Maximale Tiefe

% Cell Array für einzelne Punktewolken
pc = cell(length(dispFiles), 1);

%% Schritt 2: Dichte Rekonstruktion


for i = 1:length(dispFiles)

    imgL = im2gray(readimage(image_data_L, i));

    % Disparitätsbild laden
    dispImg = imread(fullfile('./img/disp', dispFiles(i).name));

    % Punktewolke rekonstruieren
    pc{i} = helper_reconstructScene( ...
        dispImg, K, imgL, zlimit, B);

    % Zugehörige Kamerapose aus der Trajektorie laden
    R = views_real.Orientation{i};
    t = views_real.Location{i};
    % 3D-Koordinaten der Punktewolke auslesen
    points = pc{i}.Location;

    % Punkte in das Referenzkoordinatensystem transformieren
    pointsTransformed = points * R + t;

    % Transformierte Punktewolke erstellen
    pc{i} = pointCloud(pointsTransformed, ...
        'Color', pc{i}.Color);

    fprintf('Punktewolke %d: %d Punkte\n', ...
        i, pc{i}.Count);

end

%% Schritt 3: Punktewolke anzeigen

figure;
pcshow(pc{1});
title('Erste rekonstruierte Punktewolke');
xlabel('X');
ylabel('Y');
zlabel('Z');


pcAll = pc{1};

for i = 2:length(pc)
    pcAll = pcmerge(pcAll, pc{i}, 0.01);
end

figure;
pcshow(pcAll);
title('Zusammengeführte Punktwolke');
xlabel('X');
ylabel('Y');
zlabel('Z');
axis equal;

%% 7.1.9.2 Pseudocode – 8-Punkte-Algorithmus

% Input: Mindestens 8 korrespondierende Punktepaare pL, pR
%        (keine Outlier)

% Schritt 1: Lineares homogenes Gleichungssystem aufstellen
% Epipolare Bedingung: pR' * F * pL = 0

% Schritt 2: Gleichungssystem in Matrix-Vektor-Darstellung
% überführen (A*x = 0)
%
% for i = 1:n
%     ul = pL(i,1)
%     vl = pL(i,2)
%     ur = pR(i,1)
%     vr = pR(i,2)
%
%     A(i,:) = [ur*ul, ur*vl, ur, ...
%               vr*ul, vr*vl, vr, ul, vl, 1]
% end

% Schritt 3: Gleichungssystem mittels SVD lösen
% [U, D, V] = svd(A)
% x = V(:,end)

% Fundamentalmatrix aus dem Lösungsvektor aufstellen
% F_approx = reshape(x, 3, 3)'

% Schritt 4: Eigenschaften der F-Matrix erzwingen
% [U, D, V] = svd(F_approx)
% D(3,3) = 0
% F = U * D * V'

% Output: Fundamentalmatrix F

%% 7.1.10.2 Pseudocode – Stereotriangulation

% Input: Rotation R, Translation T, 
%        korrespondierende Punkte pl, pr

% Basisvektor
% B = T

% Schritt 1: Lineares inhomogenes Gleichungssystem

% Senkrechten Vektor berechnen
% w = cross(pl, R*pr)

% Gleichungssystem aufstellen
% A = [pl, -R*pr, w]

% Gleichungssystem lösen
% x = A \ B

% Unbekannte bestimmen
% a0 = x(1)
% b0 = x(2)
% c0 = x(3)

% Schritt 2: 3D-Punkt berechnen
% P = a0*pl + 0.5*c0*w

% Output: Rekonstruierter 3D-Punkt P


%% 7.1.10.2 Pseudocode – pose_From_E_Matrix

% Input: E-Matrix, korrespondierende Punkte pl, pr

% Schritt 1: Vier mögliche Lösungen berechnen

% Singulärwertzerlegung
% [U, D, V] = svd(E)

% Hilfsmatrix definieren
% W = [0 -1 0;
%      1  0 0;
%      0  0 1]

% Zwei mögliche Rotationsmatrizen berechnen
% R1 = U * W' * V'
% R2 = U * W * V'

% Falls det(R1) = -1, E negieren und SVD erneut durchführen

% Zwei mögliche S berechnen
% S1 = V * W * D * V'
% S2 = V * W' * D * V'

% Vier mögliche Kombinationen bilden
% (R1, S1), (R1, -S1), (R2, S2), (R2, -S2)

% Schritt 2: Plausibilitätstest

% for jede der vier Kombinationen
%     Translationsvektor T aus S extrahieren
%     3D-Punkte mittels Stereotriangulation berechnen
%     Prüfen, ob Zl > 0 und Zr > 0
% end

% Lösung mit den meisten Punkten vor beiden Kameras auswählen

% Output: Rotation R, Translation T