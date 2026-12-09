
function pc = helper_reconstructScene(disp, K, img, zlimit, B)

    % Disparitätsbild in double umwandeln
    disp = double(disp);

    % Grauwertbild sicherstellen
    img = im2gray(img);

    % Bilddimensionen angleichen
    if ~isequal(size(disp), size(img))
        img = imresize(img, size(disp));
    end

    % Kameraparameter auslesen
    fx = K(1,1);
    fy = K(2,2);
    cx = K(3,1);
    cy = K(3,2);

    % Bildgröße
    [height, width] = size(disp);

    % Pixelkoordinaten erzeugen
    [u, v] = meshgrid(1:width, 1:height);

    % Tiefe berechnen
    Z = (fx * B) ./ disp;

    % X und Y berechnen
    X = ((u - cx) .* Z) ./ fx;
    Y = ((v - cy) .* Z) ./ fy;

    % Gültige Punkte bestimmen
    validMask = disp > 0 & ...
                isfinite(Z) & ...
                Z > 0 & ...
                Z < zlimit;

    % Punktkoordinaten extrahieren
    points = [X(validMask), ...
              Y(validMask), ...
              Z(validMask)];

    % Grauwerte extrahieren
    colors = img(validMask);

    % Grauwert auf drei Farbkanäle erweitern
    colors = repmat(colors, 1, 3);

    % Punktwolke mit Farbwerten erzeugen
    pc = pointCloud(points, 'Color', colors);

    % Störpunkte entfernen
    if pc.Count > 10
        pc = pcdenoise(pc);
    end

end
