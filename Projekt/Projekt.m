% Teil 1: 7.2.2
%% Schritt 0: Initialisierung

% Bilder laden
image_data_L = imageDatastore('./img/left');

% Kameraparameter
K = [615 0 320; 0 615 240; 0 0 1]';

camera_params = cameraParameters('IntrinsicMatrix', K);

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
    % Fundamentalmatrix berechnen
    [F, inlinersIndex] = estimateFundamentalMatrix(matchedPoints1, matchedPoints2, "Method", "RANSAC");
    % E-Matrix berechnen
    % Essential-Matrix berechnen
    [E, inlierIndexE] = estimateEssentialMatrix(matchedPoints1, matchedPoints2, camera_params);
    % Matches visualisieren
    figure;
    showMatchedFeatures(img1Gray, imgGray, ...
        matchedPoints1, matchedPoints2, 'montage');
    title(['Feature Matching: Bild 1 und Bild ', num2str(i)]);
    % Inlier visualisieren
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
end

% VideoPlayer schließen
release(videoPlayer);


% Teil 2: 7.2.3
%% Bilder laden und Daten laden
image_data_L = imageDatastore('./img/left');
image_data_R = imageDatastore('./img/right');
K =  [615 0 320; 0 615 240; 0 0 1]';
camera_params = cameraParameters('IntrinsicMatrix', K);

% Lade Trajektorie
load('vSet_real.mat', 'vSet_real');

dispFiles = dir('./img/disp/*.jpg');

% Parameter
B = 1;       % Basisabstand
zlimit = 15;   % Maximale Tiefe

% Cell Array für einzelne Punktewolken
pc = cell(length(dispFiles), 1);

%% Schritt 2: Dichte Rekonstruktion

views = vSet_real.Views;

for i = 1:length(dispFiles)

    imgL = im2gray(readimage(image_data_L, i));

    % Disparitätsbild laden
    dispImg = imread(fullfile('./img/disp', dispFiles(i).name));

    % Punktewolke rekonstruieren
    pc{i} = helper_reconstructScene( ...
        dispImg, K, imgL, zlimit, B);

    % Zugehörige Kamerapose aus der Trajektorie laden
    poseIdx = find(views.ViewId == i, 1);

    % Prüfen, ob eine Pose vorhanden ist
    if isempty(poseIdx)
        fprintf('Keine Kamerapose für Bild %d gefunden.\n', i);
        continue;
    end

    R = views.Orientation{poseIdx};
    t = views.Location{poseIdx};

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