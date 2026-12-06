%% DRON Z LIDAREM 3D - UPROSZCZONA SYMULACJA + WIZUALIZACJA 3D (UAV Toolbox)
% Lidar 3D buduje woksowa mape zajetosci, planer BFS wyznacza sciezke 3D,
% a prosty regulator predkosci prowadzi drona po sciezce.
%
% Usuniete wzgledem pelnej wersji: wiatr i porywy, opor powietrza, dynamika
% przechylow, wykrywanie utkniecia, druga inflacja przeszkod, walidacja kalibracji.
% Wizualizacja: tylko widok 3D (Crazyflie + kamera) i wykresy koncowe.
% Model drona w 3D sie NIE przechyla (tylko obraca kursem i kreci smiglami).
%
% Klawisz C przelacza kamere: za dronem / caly obszar.

clear; close all; clc;

%% ------------------------- PARAMETRY ------------------------------------
numerScenariusza = 4;                 % 1..5
scen = pobierzScenariusz(numerScenariusza);
fprintf("Scenariusz %d: %s\n",numerScenariusza,scen.nazwa);

par.krokCzasu = 0.1;                % krok symulacji [s]
par.czasMax   = scen.czasMax;       % maks. czas lotu [s]
par.grawitacja = 9.81;

% ruch
par.predkoscMax    = 4;             % maks. predkosc pozioma [m/s]
par.predkoscPionMax = 2;            % maks. predkosc pionowa [m/s]
par.przyspMax      = 3;             % maks. przyspieszenie [m/s^2]
par.wzmocnieniePredkosci = 2.5;     % wzmocnienie regulatora predkosci [1/s]
par.wzmocnienieKursu = 2.0;         % wzmocnienie petli kursu
par.kursMaxSzybkosc  = 1.5;         % maks. predkosc katowa kursu [rad/s]
par.promienCelu    = 1.0;           % promien dolotu do celu [m]
par.promienKolizji = 0.3;           % kolizja, gdy odleglosc od powierzchni < [m]
par.promienDrona   = 0.35;          % promien drona [m]

% lidar
par.lidarZasieg = 35;  par.lidarAzymut = 2;  par.lidarElewacja = [-50 50];  par.lidarElewacjaRozdz = 5;
par.ignorujPodloze = 1.0;           % ignoruj echa nizej niz [m] (podloze)
par.minZasieg      = 0.5;           % ignoruj echa blizej niz [m]

% mapa i planer
par.rozmiarWoksela  = 0.5;          % rozmiar woksela [m]
par.zapasBezp       = 0.45;         % zapas bezpieczenstwa ponad promien drona [m]
par.minWysokosc     = 1.5;          % minimalna wysokosc lotu [m]
par.planujCo        = 2.0;          % planowanie cykliczne [s]
par.planujMinOdstep = 0.5;          % min. odstep miedzy planami wymuszonymi [s]
par.dlugoscMarchewki = 2.5;         % odleglosc "marchewki" przed dronem [m]

% lokalne odpychanie od ech lidaru
par.odlOdpychania = 1.5;  par.odlBezp = 0.4;  par.silaOdpychania = 0.15;  par.odlStopu = 0.8;

% wizualizacja 3D
wiz.tryb3D          = "crazyflie";  % "crazyflie" = wlasny widok 3D, "scenario" = show3D z UAV Toolbox
wiz.skalaDrona      = 8;            % powiekszenie modelu Crazyflie
wiz.kamera          = "follow";     % "follow" = za dronem, "overview" = caly obszar (klawisz C)
wiz.kameraOdleglosc = 10;           % odleglosc kamery za dronem [m]
wiz.kameraWysokosc  = 4;            % wysokosc kamery nad dronem [m]
wiz.rysujCo         = 2;            % rysuj co N krokow symulacji
wiz.plikSTL         = "";           % opcjonalnie: plik STL Crazyflie
wiz.jednostkaSTL    = 0.001;        % jednostka STL -> metry

startPoz = scen.start;
celPoz  = scen.cel;

%% ------------------------- KALIBRACJA OSI -------------------------------
[zamienXY,mapowanieOsi,bladKalibracji] = kalibrujOsie(par);
fprintf("Kalibracja osi lidaru: blad %.2f m\n",bladKalibracji);
fprintf("  wynik kalibracji: zamienXY = %d, mapowanieOsi = [%s]\n",zamienXY,num2str(mapowanieOsi));
if bladKalibracji > 0.5
    warning("Dopasowanie lidaru do przeszkod jest slabe - sprawdz konwencje osi.");
end

%% ------------------------- SCENA ----------------------------------------
[scena,platforma,lidar] = zbudujScene(par,scen,startPoz,zamienXY);

%% ------------------------- WIZUALIZACJA ---------------------------------
okno = figure("Name",sprintf("Dron + lidar 3D - scenariusz %d",numerScenariusza),"Position",[40 40 1100 760]);
okno.UserData = struct("camMode",wiz.kamera);
okno.KeyPressFcn = @klawiszKamery;
uklad  = tiledlayout(okno,1,1,"TileSpacing","compact");

osie3D = nexttile(uklad,1);
if wiz.tryb3D == "crazyflie"
    rysujScene3D(osie3D,scen,startPoz,celPoz);
    modelDrona      = stworzCrazyflie(osie3D,wiz);
    liniaSladu = plot3(osie3D,startPoz(1),startPoz(2),startPoz(3),"-","Color",[0.1 0.3 0.9],"LineWidth",1.5);
    liniaPlanu  = plot3(osie3D,nan,nan,nan,"m--","LineWidth",1.2);
    punktyLidaru   = plot3(osie3D,nan,nan,nan,".","Color",[1 0.35 0],"MarkerSize",5);
    ustawPozeCrazyflie(modelDrona,startPoz,atan2(celPoz(2)-startPoz(2),celPoz(1)-startPoz(1)),wiz.skalaDrona,0);
    title(osie3D,sprintf("3D (Crazyflie) - %s   [C = zmiana kamery]",scen.nazwa));
else
    show3D(scena,"Parent",osie3D);
    view(osie3D,-40,35); title(osie3D,sprintf("Scena 3D - %s",scen.nazwa));
end

%% ------------------------- PETLA SYMULACJI ------------------------------
setup(scena);

poz = startPoz;  predkosc = [0 0 0];
kurs = atan2(celPoz(2)-poz(2),celPoz(1)-poz(1));
katSmigiel = 0;                         % kat obrotu smigiel (tylko wizualizacja)

mapa = stworzMape(scen,par);
punktyTrasy  = [startPoz; celPoz];
czasPlanu = -inf;  liczbaPorazek = 0;  liczbaPlanow = 0;
punktySwiat = zeros(0,3);
slad = poz;  czasLog = [];  odlNajblizszaLog = [];  odlPrawdziwaLog = [];  predkoscLog = [];
nrKroku = 0;  dolecial = false;  rozbity = false;

while scena.CurrentTime < par.czasMax
    % --- ustaw drona i przesun symulacje ---
    macierzObrotu = obrotKursu(kurs);
    move(platforma,[naUkladSceny(poz) naUkladSceny(predkosc) 0 0 0 kwaternionOrientacji(macierzObrotu) 0 0 0]);
    advance(scena);
    updateSensors(scena);
    czas = scena.CurrentTime;

    % --- lidar -> punkty swiata -> mapa ---
    [jestNowySkan,~,chmura] = read(lidar);
    if jestNowySkan && ~isempty(chmura)
        punkty = reshape(chmura.Location,[],3);
        punkty(any(~isfinite(punkty),2),:) = [];
        punkty(vecnorm(punkty,2,2) < par.minZasieg,:) = [];
        punktySwiat = punktyNaSwiat(punkty,poz,macierzObrotu,mapowanieOsi);
        punktySwiat(punktySwiat(:,3) < par.ignorujPodloze,:) = [];
        mapa = aktualizujMape(mapa,punktySwiat);
    end

    % --- planowanie (cyklicznie lub gdy sciezka zablokowana) ---
    trzebaPlanowac = (czas - czasPlanu >= par.planujCo) || ...
               (czas - czasPlanu >= par.planujMinOdstep && trasaZablokowana(mapa,punktyTrasy,poz));
    if trzebaPlanowac
        [nowaTrasa,planOk] = planujBFS(mapa,poz,celPoz);
        czasPlanu = czas;
        if planOk
            punktyTrasy = nowaTrasa;  liczbaPlanow = liczbaPlanow + 1;  liczbaPorazek = 0;
        else
            punktyTrasy = poz;  liczbaPorazek = liczbaPorazek + 1;             % brak drogi: zawis
            if liczbaPorazek >= 3
                mapa = wyczyscMape(mapa);  liczbaPorazek = 0;
                fprintf("  t=%.0f s: brak drogi - czyszcze mape\n",czas);
            end
        end
    end

    % --- sledzenie sciezki ("marchewka") ---
    [~,nrOdcinkaSciezki] = najblizszyPunktTrasy(punktyTrasy,poz);
    if nrOdcinkaSciezki > 1, punktyTrasy = punktyTrasy(nrOdcinkaSciezki:end,:); end
    [marchewka,ileZostalo] = punktMarchewki(punktyTrasy,poz,par.dlugoscMarchewki);
    kierunekMarchewki  = marchewka - poz;
    chcianaPredkosc = min(par.predkoscMax,0.7*ileZostalo+0.3);
    predkoscSciezki = kierunekMarchewki / max(norm(kierunekMarchewki),1e-6) * chcianaPredkosc;
    [predkoscOdpychania,odlNajblizsza,odlNaWprost] = odpychanie3D(poz,punktySwiat,par,predkoscSciezki);
    predkoscZadana  = predkoscSciezki + predkoscOdpychania;

    limitPredkosci = 0.5 + sqrt(max(0,2*0.5*par.przyspMax*(odlNaWprost - par.odlStopu)));
    predkoscPozioma = norm(predkoscZadana(1:2));  limitPoziomy = min(par.predkoscMax,limitPredkosci);
    if predkoscPozioma > limitPoziomy, predkoscZadana(1:2) = predkoscZadana(1:2) / predkoscPozioma * limitPoziomy; end
    predkoscZadana(3) = min(max(predkoscZadana(3),-par.predkoscPionMax),par.predkoscPionMax);

    % --- prosty model ruchu: regulator P predkosci z limitem przyspieszenia ---
    przyspZadane = par.wzmocnieniePredkosci*(predkoscZadana - predkosc);
    normaPrzysp = norm(przyspZadane);
    if normaPrzysp > par.przyspMax, przyspZadane = przyspZadane/normaPrzysp*par.przyspMax; end
    predkosc = predkosc + przyspZadane*par.krokCzasu;
    poz = poz + predkosc*par.krokCzasu;

    % --- kurs: patrz w strone ruchu ---
    if norm(predkoscZadana(1:2)) > 0.5
        kursChciany  = atan2(predkoscZadana(2),predkoscZadana(1));
        bladKursu  = atan2(sin(kursChciany-kurs),cos(kursChciany-kurs));
        kurs = kurs + max(min(par.wzmocnienieKursu*bladKursu,par.kursMaxSzybkosc),-par.kursMaxSzybkosc)*par.krokCzasu;
    end

    % --- predkosc krecenia smigiel (tylko wizualizacja) ---
    ciag = norm([przyspZadane(1:2) par.grawitacja+przyspZadane(3)]);

    % --- log ---
    odlPrawdziwa = odlegloscPrawdziwa(poz,scen);       % prawda terenowa (tylko do oceny)
    slad(end+1,:)            = poz;                    %#ok<SAGROW>
    czasLog(end+1)           = czas;                   %#ok<SAGROW>
    odlNajblizszaLog(end+1)  = odlNajblizsza;          %#ok<SAGROW>
    odlPrawdziwaLog(end+1)   = odlPrawdziwa;           %#ok<SAGROW>
    predkoscLog(end+1)       = norm(predkosc);         %#ok<SAGROW>

    % --- rysowanie ---
    nrKroku = nrKroku + 1;
    katSmigiel = katSmigiel + 0.8 + 1.2*sqrt(max(ciag,0)/par.grawitacja);
    if mod(nrKroku,wiz.rysujCo) == 0
        if wiz.tryb3D == "crazyflie"
            ustawPozeCrazyflie(modelDrona,poz,kurs,wiz.skalaDrona,katSmigiel);
            set(liniaSladu,"XData",slad(:,1),"YData",slad(:,2),"ZData",slad(:,3));
            set(liniaPlanu,"XData",[poz(1); punktyTrasy(:,1)],"YData",[poz(2); punktyTrasy(:,2)],"ZData",[poz(3); punktyTrasy(:,3)]);
            if ~isempty(punktySwiat)
                set(punktyLidaru,"XData",punktySwiat(:,1),"YData",punktySwiat(:,2),"ZData",punktySwiat(:,3));
            end
            aktualizujKamere(osie3D,okno,poz,kurs,wiz);
        else
            show3D(scena,"Time",czas,"FastUpdate",true,"Parent",osie3D);
        end
        title(osie3D,sprintf("t=%.1f s   v=%.1f m/s   z=%.1f m   [C = zmiana kamery]", ...
            czas,norm(predkosc),poz(3)));
        drawnow limitrate;
    end

    % --- warunki konca ---
    if odlPrawdziwa < par.promienKolizji, rozbity = true; break; end
    if norm(poz - celPoz) < par.promienCelu, dolecial = true; break; end
end

% --- ostatnia klatka ---
if wiz.tryb3D == "crazyflie"
    ustawPozeCrazyflie(modelDrona,poz,kurs,wiz.skalaDrona,katSmigiel);
    set(liniaSladu,"XData",slad(:,1),"YData",slad(:,2),"ZData",slad(:,3));
end
drawnow;

%% ------------------------- PODSUMOWANIE ---------------------------------
dlugosc = sum(vecnorm(diff(slad),2,2));
if dolecial
    fprintf("Scenariusz %d: cel osiagniety po %.1f s. Droga %.0f m, planow: %d.\n", ...
        numerScenariusza,czasLog(end),dlugosc,liczbaPlanow);
    fprintf("  min. odleglosc od przeszkody (prawda): %.2f m\n",min(odlPrawdziwaLog));
elseif rozbity
    fprintf("KOLIZJA w t = %.1f s, pozycja (%.1f, %.1f, %.1f), odleglosc do przeszkody %.2f m.\n", ...
        czasLog(end),poz(1),poz(2),poz(3),odlPrawdziwaLog(end));
    fprintf("  Sprobuj zwiekszyc par.zapasBezp lub zmniejszyc par.predkoscMax / par.dlugoscMarchewki.\n");
else
    fprintf("Nie dolecial do celu w czasie %.0f s (planow: %d).\n",par.czasMax,liczbaPlanow);
end

figure("Name","Wyniki lotu","Position",[100 80 900 600]);
subplot(2,1,1);
plot(czasLog,odlPrawdziwaLog,"LineWidth",1.5); hold on; plot(czasLog,min(odlNajblizszaLog,10),"--");
yline(par.promienKolizji,"r--","prog kolizji"); grid on; ylim([0 10]);
ylabel("[m]"); legend("odleglosc do przeszkody (prawda)","najblizsze echo lidaru","Location","northeast");
title("Odleglosc do najblizszej przeszkody");
subplot(2,1,2);
yyaxis left;  plot(czasLog,predkoscLog,"LineWidth",1.2); ylabel("predkosc [m/s]");
yyaxis right; plot(czasLog,slad(2:end,3),"LineWidth",1.2); ylabel("wysokosc [m]");
grid on; xlabel("t [s]"); title("Predkosc i wysokosc");

%% ======================== FUNKCJE LOKALNE ================================

% ------------------------------ SCENARIUSZE -------------------------------
function bryly = scianaX(x0,x1,y0,y1,wysokosc,otwor)
% Sciana wzdluz osi x (grubosc y0..y1, podana wysokosc) z oknem otwor = [xa xb za zb].
    bryly = [x0 y0 otwor(1) y1 0 wysokosc; ...
         otwor(2) y0 x1 y1 0 wysokosc; ...
         otwor(1) y0 otwor(2) y1 0 otwor(3); ...
         otwor(1) y0 otwor(2) y1 otwor(4) wysokosc];
end

function bryly = scianaY(x0,x1,y0,y1,wysokosc,otwor)
% Sciana wzdluz osi y (grubosc x0..x1, podana wysokosc) z oknem otwor = [ya yb za zb].
    bryly = [x0 y0 x1 otwor(1) 0 wysokosc; ...
         x0 otwor(2) x1 y1 0 wysokosc; ...
         x0 otwor(1) x1 otwor(2) 0 otwor(3); ...
         x0 otwor(1) x1 otwor(2) otwor(4) wysokosc];
end

function scen = pobierzScenariusz(numer)
% walce = [x y r z0 z1], bryly = [x0 y0 x1 y1 z0 z1], start/cel = [x y z].
    scen.wysPrzeszkod = 20;
    switch numer
        case 1
            scen.nazwa  = "1: latwy - kolumny, niski blok (nad), blok zawieszony (pod)";
            scen.start = [0 0 3];  scen.cel = [50 50 6];
            scen.obszar  = [-10 65 -10 65];  scen.maxWysokosc = 14;  scen.czasMax = 150;
            scen.walce = [22 20 3 0 20; 30 40 2.5 0 20];
            scen.bryly = [34 22 40 30 0 20; 10 30 16 36 0 8; 42 40 44 56 0 20; 20 5 28 11 6 20];
        case 2
            scen.nazwa  = "2: sredni - sciana z oknem 7x6 m";
            scen.start = [0 0 3];  scen.cel = [45 78 6];
            scen.obszar  = [-10 70 -10 90];  scen.maxWysokosc = 14;  scen.czasMax = 200;
            scen.walce = [14 10 3 0 20; 26 20 3.5 0 20; 10 30 3 0 20; 46 14 3 0 20; 40 30 4 0 20];
            scen.bryly = [scianaX(-10,70,42,44,20,[28 35 3 9]); ...
                       8 60 16 68 0 20; 40 58 46 66 0 20; 28 68 36 72 8 20];
        case 3
            scen.nazwa  = "3: trudny - trzy bramy 6x5 m na roznych wysokosciach";
            scen.start = [0 0 3];  scen.cel = [48 92 7];
            scen.obszar  = [-10 60 -10 100];  scen.maxWysokosc = 16;  scen.czasMax = 280;
            scen.walce = [24 10 3 0 20; 5 38 3 0 20; 28 38 3.5 0 20; 18 62 3 0 20; ...
                       42 64 3 0 20; 50 86 3 0 20];
            scen.bryly = [scianaX(-10,60,25,26,20,[8 14 2.5 8]); ...
                       scianaX(-10,60,50,51,20,[40 46 9 14]); ...
                       scianaX(-10,60,75,76,20,[18 24 3 8]); ...
                       22 55 36 57 5 20];
        case 4
            scen.nazwa  = "4: bardzo trudny - tunel, slalom i ciasne bramy 5x4.5 m";
            scen.start = [5 0 3];  scen.cel = [40 100 6];
            scen.obszar  = [-10 70 -10 110];  scen.maxWysokosc = 16;  scen.czasMax = 350;
            scen.walce = [20 48 3 0 20; 38 52 3 0 20; 10 58 2.5 0 20; 30 60 3 0 20; 50 56 3 0 20];
            scen.bryly = [-10 22 28 40 0 20; 33 22 70 40 0 20; 28 22 33 40 8 20; ...
                       scianaX(-10,70,66,67,20,[44 49 3 7.5]); ...
                       scianaX(-10,70,78,79,20,[16 21 9 13.5]); ...
                       scianaX(-10,70,90,91,20,[30 35 4 8.5])];
        case 5
            scen.nazwa  = "5: ekstremalny - pulapka U z oknem, sciana z oknem 5x5 m, zygzak";
            scen.start = [0 0 3];  scen.cel = [90 90 8];
            scen.obszar  = [-10 100 -10 100];  scen.maxWysokosc = 16;  scen.czasMax = 450;
            scen.walce = [20 25 3 0 20; 25 60 3 0 20; 70 20 3 0 20; 85 45 3 0 20; ...
                       40 72 3 0 20; 75 92 3 0 20];
            scen.bryly = [scianaY(58,61,30,60,20,[42 48 4 9]); ...
                       38 57 61 60 0 20; 38 30 61 33 0 20; ...
                       62 68 100 70 0 20; ...
                       scianaX(-10,100,80,82,20,[40 45 4 9]); ...
                       4 40 12 52 0 20; 48 10 56 18 7 20; 60 86 68 94 9 20];
        otherwise
            error("Nieznany scenariusz: %d",numer);
    end
end

function scenKal = scenariuszKalibracji()
% Mala, znana scena do kalibracji osi lidaru (dron na wys. 5 m).
    scenKal.obszar = [-10 65 -10 65];
    scenKal.walce  = [22 20 3 0 20; 30 40 2.5 0 20];
    scenKal.bryly  = [34 22 40 30 0 20; 10 30 16 36 0 20];
    scenKal.pozKalibracji = [20 30 5];
end

function [scena,platforma,lidar] = zbudujScene(par,scen,startPoz,zamienXY)
% Buduje scene, drona i lidar 3D. Scena UAV Toolbox jest w ukladzie NED.
    scena = uavScenario("UpdateRate",1/par.krokCzasu,"StopTime",par.czasMax, ...
        "ReferenceLocation",[0 0 0]);
    % zamienXY (z kalibracji): czy w meshach zamienic kolejnosc x i y
    xyWgUkladu = @(punkty) punkty(:, jesliTo(zamienXY,[2 1],[1 2]));

    obszar = scen.obszar;
    addMesh(scena,"polygon",{xyWgUkladu([obszar(1) obszar(3); obszar(2) obszar(3); obszar(2) obszar(4); obszar(1) obszar(4)]),[-0.1 0]},[0.45 0.65 0.45]);
    for i = 1:size(scen.walce,1)
        walec = scen.walce(i,:);
        addMesh(scena,"cylinder",{[xyWgUkladu(walec(1:2)) walec(3)],walec(4:5)},[0.6 0.3 0.2]);
    end
    for i = 1:size(scen.bryly,1)
        bryla = scen.bryly(i,:);
        wierzcholki = [bryla(1) bryla(2); bryla(3) bryla(2); bryla(3) bryla(4); bryla(1) bryla(4)];
        addMesh(scena,"polygon",{xyWgUkladu(wierzcholki),bryla([5 6])},[0.5 0.5 0.55]);
    end

    platforma = uavPlatform("UAV",scena,"InitialPosition",naUkladSceny(startPoz));
    updateMesh(platforma,"quadrotor",{0.5},[1 0 0],eul2tform([0 0 0]));   % mala obudowa

    modelLidaru = uavLidarPointCloudGenerator( ...
        "AzimuthResolution",par.lidarAzymut, ...
        "ElevationLimits",par.lidarElewacja, ...
        "ElevationResolution",par.lidarElewacjaRozdz, ...
        "MaxRange",par.lidarZasieg, ...
        "UpdateRate",1/par.krokCzasu, ...
        "HasOrganizedOutput",false);
    lidar = uavSensor("Lidar",platforma,modelLidaru,"MountingLocation",naUkladSceny([0 0 0.2]));
end

% ------------------------- ORIENTACJA I UKLADY ----------------------------
function macierzObrotu = obrotKursu(kat)
% Obrot wokol osi Z (kurs): cialo -> swiat ENU.
    macierzObrotu = [cos(kat) -sin(kat) 0; sin(kat) cos(kat) 0; 0 0 1];
end

function kwaternion = kwaternionOrientacji(macierzObrotu)
% Kwaternion [w x y z] orientacji dla move(). Cialo FRD -> NED.
    macierzObrotu = [0 1 0; 1 0 0; 0 0 -1] * macierzObrotu * diag([1 -1 -1]);
    kwaternion = macierzNaKwaternion(macierzObrotu);
end

function kwaternion = macierzNaKwaternion(macierzObrotu)
% Macierz obrotu -> kwaternion [w x y z] (bez toolboxow).
    slad = trace(macierzObrotu);
    if slad > 0
        skala = sqrt(slad+1)*2;
        w = 0.25*skala; x = (macierzObrotu(3,2)-macierzObrotu(2,3))/skala; y = (macierzObrotu(1,3)-macierzObrotu(3,1))/skala; z = (macierzObrotu(2,1)-macierzObrotu(1,2))/skala;
    elseif macierzObrotu(1,1) > macierzObrotu(2,2) && macierzObrotu(1,1) > macierzObrotu(3,3)
        skala = sqrt(1+macierzObrotu(1,1)-macierzObrotu(2,2)-macierzObrotu(3,3))*2;
        w = (macierzObrotu(3,2)-macierzObrotu(2,3))/skala; x = 0.25*skala; y = (macierzObrotu(1,2)+macierzObrotu(2,1))/skala; z = (macierzObrotu(1,3)+macierzObrotu(3,1))/skala;
    elseif macierzObrotu(2,2) > macierzObrotu(3,3)
        skala = sqrt(1+macierzObrotu(2,2)-macierzObrotu(1,1)-macierzObrotu(3,3))*2;
        w = (macierzObrotu(1,3)-macierzObrotu(3,1))/skala; x = (macierzObrotu(1,2)+macierzObrotu(2,1))/skala; y = 0.25*skala; z = (macierzObrotu(2,3)+macierzObrotu(3,2))/skala;
    else
        skala = sqrt(1+macierzObrotu(3,3)-macierzObrotu(1,1)-macierzObrotu(2,2))*2;
        w = (macierzObrotu(2,1)-macierzObrotu(1,2))/skala; x = (macierzObrotu(1,3)+macierzObrotu(3,1))/skala; y = (macierzObrotu(2,3)+macierzObrotu(3,2))/skala; z = 0.25*skala;
    end
    kwaternion = [w x y z] / norm([w x y z]);
end

function punktySwiat = punktyNaSwiat(punkty,poz,macierzObrotu,mapowanieOsi)
% Punkty lidaru (uklad czujnika) -> swiat ENU. mapowanieOsi = [i1 i2 znakX znakY znakZ] z kalibracji.
    wUkladzieDrona = [mapowanieOsi(3)*punkty(:,mapowanieOsi(1)), mapowanieOsi(4)*punkty(:,mapowanieOsi(2)), mapowanieOsi(5)*punkty(:,3)];
    poczatekLidaru  = poz + (macierzObrotu*[0;0;0.2])';
    punktySwiat = wUkladzieDrona*macierzObrotu' + poczatekLidaru;
end

function punkty = skanZPozycji(scena,platforma,lidar,poz,kurs,par)
% Ustawia drona w poz z kursem kurs i zwraca surowe punkty lidaru (do kalibracji).
    kwaternion = kwaternionOrientacji(obrotKursu(kurs));
    punkty = zeros(0,3);
    for k = 1:6
        move(platforma,[naUkladSceny(poz) 0 0 0 0 0 0 kwaternion 0 0 0]);
        advance(scena); updateSensors(scena);
        [jestNowy,~,chmura] = read(lidar);
        if jestNowy && ~isempty(chmura)
            surowe = reshape(chmura.Location,[],3);
            surowe(any(~isfinite(surowe),2),:) = [];
            surowe(vecnorm(surowe,2,2) < par.minZasieg,:) = [];
            if ~isempty(surowe), punkty = surowe; return; end
        end
    end
end

function blad = bladPercentylowy(wartosci)
% 60. percentyl bledu (odporny na punkty odstajace).
    posortowane = sort(wartosci(:));
    blad = posortowane(max(1,ceil(0.6*numel(posortowane))));
end

function [najlepszeZamienXY,mapowanieOsi,najmniejszyBlad] = kalibrujOsie(par)
% Dobiera kolejnosc XY meshy i mapowanie osi czujnika tak, by
% punkty lidaru lezaly na znanych przeszkodach.
    scenKal = scenariuszKalibracji();
    mozliweMapowania = zeros(0,5);
    for kolejnosc = [1 2; 2 1]'
        for znakX = [1 -1]
            for znakY = [1 -1]
                for znakZ = [1 -1]
                    mozliweMapowania(end+1,:) = [kolejnosc' znakX znakY znakZ]; %#ok<AGROW>
                end
            end
        end
    end
    najmniejszyBlad = inf; najlepszeZamienXY = false; mapowanieOsi = mozliweMapowania(1,:);

    for zamienXY = [false true]
        [scena,platforma,lidar] = zbudujScene(par,scenKal,scenKal.pozKalibracji,zamienXY);
        setup(scena);
        punkty = skanZPozycji(scena,platforma,lidar,scenKal.pozKalibracji,0,par);
        if size(punkty,1) < 5, continue; end
        for k = 1:size(mozliweMapowania,1)
            wSwiecie = punktyNaSwiat(punkty,scenKal.pozKalibracji,eye(3),mozliweMapowania(k,:));
            blad = bladPercentylowy(abs(odlegloscPrawdziwa(wSwiecie,scenKal)));
            if blad < najmniejszyBlad, najmniejszyBlad = blad; najlepszeZamienXY = zamienXY; mapowanieOsi = mozliweMapowania(k,:); end
        end
    end
end

% ------------------------- PRAWDA TERENOWA (do oceny) ---------------------
function odl = odlegloscPrawdziwa(punkty,scen)
% Odleglosc punktow (Nx3) do najblizszej przeszkody lub podloza
% (ujemna = wewnatrz). Tylko do kalibracji i wykrywania kolizji, nie do sterowania.
    odl = punkty(:,3);
    for i = 1:size(scen.walce,1)
        walec  = scen.walce(i,:);
        odlOdOsi = hypot(punkty(:,1)-walec(1),punkty(:,2)-walec(2)) - walec(3);
        odlPion = max(walec(4)-punkty(:,3),punkty(:,3)-walec(5));
        przenikanie  = max(odlOdOsi,odlPion);
        odlDoBryly = hypot(max(odlOdOsi,0),max(odlPion,0));
        odlDoBryly(przenikanie<0) = przenikanie(przenikanie<0);
        odl = min(odl,odlDoBryly);
    end
    for i = 1:size(scen.bryly,1)
        bryla  = scen.bryly(i,:);
        rx = max(bryla(1)-punkty(:,1),punkty(:,1)-bryla(3));
        ry = max(bryla(2)-punkty(:,2),punkty(:,2)-bryla(4));
        rz = max(bryla(5)-punkty(:,3),punkty(:,3)-bryla(6));
        przenikanie  = max(max(rx,ry),rz);
        odlDoBryly = sqrt(max(rx,0).^2 + max(ry,0).^2 + max(rz,0).^2);
        odlDoBryly(przenikanie<0) = przenikanie(przenikanie<0);
        odl = min(odl,odlDoBryly);
    end
end

% ------------------------- MAPA WOKSELOWA 3D ------------------------------
function mapa = stworzMape(scen,par)
% Siatka zajetosci 3D z paddingiem (brzegi zablokowane). zablokowane = zajete
% powiekszone o promien (promienDrona + zapasBezp).
    rozmiarWoksela = par.rozmiarWoksela;
    mapa.rozmiarWoksela = rozmiarWoksela;
    mapa.poczatek = [scen.obszar(1) scen.obszar(3) par.minWysokosc];
    mapa.liczbaKomorek = [floor((scen.obszar(2)-scen.obszar(1))/rozmiarWoksela)+1, ...
             floor((scen.obszar(4)-scen.obszar(3))/rozmiarWoksela)+1, ...
             floor((scen.maxWysokosc-par.minWysokosc)/rozmiarWoksela)+1];
    promienKomorek = max(2,ceil((par.promienDrona+par.zapasBezp)/rozmiarWoksela));
    mapa.obrzeze = promienKomorek + 1;
    mapa.liczbaKomorekPelna   = mapa.liczbaKomorek + 2*mapa.obrzeze;
    wnetrze = false(mapa.liczbaKomorekPelna);
    wnetrze(mapa.obrzeze+(1:mapa.liczbaKomorek(1)),mapa.obrzeze+(1:mapa.liczbaKomorek(2)),mapa.obrzeze+(1:mapa.liczbaKomorek(3))) = true;
    mapa.wnetrze = wnetrze;
    mapa.zajete  = false(mapa.liczbaKomorekPelna);
    mapa.zablokowane  = ~wnetrze;
    mapa.sasiedzi6 = [1 -1 mapa.liczbaKomorekPelna(1) -mapa.liczbaKomorekPelna(1) mapa.liczbaKomorekPelna(1)*mapa.liczbaKomorekPelna(2) -mapa.liczbaKomorekPelna(1)*mapa.liczbaKomorekPelna(2)];
    mapa.kula = przesunieciaKuli(promienKomorek,mapa.liczbaKomorekPelna);
end

function przesuniecia = przesunieciaKuli(promien,rozmiarSiatki)
% Przesuniecia indeksow liniowych tworzace kule o podanym promieniu (w komorkach).
    [dx,dy,dz] = ndgrid(-promien:promien);
    wKuli = dx.^2 + dy.^2 + dz.^2 <= promien^2 + 0.5;
    przesuniecia = (dx(wKuli) + dy(wKuli)*rozmiarSiatki(1) + dz(wKuli)*rozmiarSiatki(1)*rozmiarSiatki(2))';
end

function mapa = wyczyscMape(mapa)
% Zapomina pomiary lidaru (brzegi zostaja zablokowane).
    mapa.zajete(:)  = false;
    mapa.zablokowane = ~mapa.wnetrze;
end

function indeks = swiatNaIndeks(mapa,punkty)
% Wspolrzedne swiata -> indeks liniowy (z przycieciem do zakresu siatki).
    indeksy = round((punkty - mapa.poczatek)/mapa.rozmiarWoksela) + 1 + mapa.obrzeze;
    indeksy(:,1) = min(max(indeksy(:,1),1),mapa.liczbaKomorekPelna(1));
    indeksy(:,2) = min(max(indeksy(:,2),1),mapa.liczbaKomorekPelna(2));
    indeksy(:,3) = min(max(indeksy(:,3),1),mapa.liczbaKomorekPelna(3));
    indeks = sub2ind(mapa.liczbaKomorekPelna,indeksy(:,1),indeksy(:,2),indeksy(:,3));
end

function mapa = aktualizujMape(mapa,punktySwiat)
% Wpisuje echa lidaru (swiat, Nx3) do mapy i powieksza przeszkody o margines.
    if isempty(punktySwiat), return; end
    i = round((punktySwiat(:,1)-mapa.poczatek(1))/mapa.rozmiarWoksela) + 1;
    j = round((punktySwiat(:,2)-mapa.poczatek(2))/mapa.rozmiarWoksela) + 1;
    k = round((punktySwiat(:,3)-mapa.poczatek(3))/mapa.rozmiarWoksela) + 1;
    wZakresie = i>=1 & i<=mapa.liczbaKomorek(1) & j>=1 & j<=mapa.liczbaKomorek(2) & k>=1 & k<=mapa.liczbaKomorek(3);
    if ~any(wZakresie), return; end
    i = i(wZakresie); j = j(wZakresie); k = k(wZakresie);

    indeksy = sub2ind(mapa.liczbaKomorekPelna,i+mapa.obrzeze,j+mapa.obrzeze,k+mapa.obrzeze);
    indeksy = unique(indeksy(~mapa.zajete(indeksy)));
    if isempty(indeksy), return; end
    mapa.zajete(indeksy) = true;
    mapa.zablokowane(indeksy + mapa.kula) = true;
end

% ------------------------- PLANER 3D --------------------------------------
function [punktyTrasy,sukces] = planujBFS(mapa,poz,cel)
% Fala BFS (6-sasiedztwo) od celu do drona, zejscie po gradiencie
% i wygladzanie ("string pulling") z testem widocznosci.
    punktyTrasy = []; sukces = false;
    zablokowaneKopia  = mapa.zablokowane;
    indeksStartu = swiatNaIndeks(mapa,poz);
    indeksCelu = swiatNaIndeks(mapa,cel);
    doOdblokowania = indeksStartu + mapa.kula;  doOdblokowania = doOdblokowania(mapa.wnetrze(doOdblokowania));  zablokowaneKopia(doOdblokowania) = false;
    doOdblokowania = indeksCelu + mapa.kula;  doOdblokowania = doOdblokowania(mapa.wnetrze(doOdblokowania));  zablokowaneKopia(doOdblokowania) = false;
    if zablokowaneKopia(indeksStartu) || zablokowaneKopia(indeksCelu), return; end

    odlOdCelu = zeros(mapa.liczbaKomorekPelna,"int16");
    znacznik = zeros(numel(zablokowaneKopia),1,"int32");
    odwiedzone  = zablokowaneKopia;
    odwiedzone(indeksCelu) = true;  odlOdCelu(indeksCelu) = 1;
    fala = indeksCelu;  krokFali = 1;
    while ~isempty(fala) && odlOdCelu(indeksStartu) == 0
        sasiedzi = fala + mapa.sasiedzi6;
        sasiedzi = sasiedzi(:);
        sasiedzi = sasiedzi(~odwiedzone(sasiedzi));
        if isempty(sasiedzi), break; end
        numery = int32((1:numel(sasiedzi))');
        znacznik(sasiedzi) = numery;
        sasiedzi = sasiedzi(znacznik(sasiedzi) == numery);          % usuniecie duplikatow
        odwiedzone(sasiedzi) = true;
        krokFali = krokFali + 1;
        odlOdCelu(sasiedzi) = int16(krokFali);
        fala = sasiedzi;
    end
    if odlOdCelu(indeksStartu) == 0, return; end

    [celX,celY,celZ] = ind2sub(mapa.liczbaKomorekPelna,indeksCelu);
    obecna = indeksStartu;  komorki = obecna;
    while odlOdCelu(obecna) > 1
        sasiedzi = obecna + mapa.sasiedzi6;
        kandydaci = sasiedzi(odlOdCelu(sasiedzi) == odlOdCelu(obecna)-1);
        if numel(kandydaci) > 1
            [kx,ky,kz] = ind2sub(mapa.liczbaKomorekPelna,kandydaci);
            [~,najlepszy] = min((kx-celX).^2 + (ky-celY).^2 + (kz-celZ).^2);
            kandydaci = kandydaci(najlepszy);
        end
        obecna = kandydaci;
        komorki(end+1,1) = obecna; %#ok<AGROW>
    end
    [ix,iy,iz] = ind2sub(mapa.liczbaKomorekPelna,komorki);
    lista = mapa.poczatek + ([ix iy iz] - mapa.obrzeze - 1)*mapa.rozmiarWoksela;

    ileKomorek = size(lista,1);
    if ileKomorek > 2, lista = lista(unique([1:4:ileKomorek ileKomorek]),:); end
    lista(1,:) = poz;  lista(end,:) = cel;

    wygladzona = lista(1,:);  i = 1;  ileWezlow = size(lista,1);
    while i < ileWezlow
        j = ileWezlow;
        while j > i+1 && ~widocznoscWolna(mapa,zablokowaneKopia,lista(i,:),lista(j,:))
            j = j - 1;
        end
        wygladzona(end+1,:) = lista(j,:); %#ok<AGROW>
        i = j;
    end
    punktyTrasy = wygladzona;  sukces = true;
end

function wolne = widocznoscWolna(mapa,zablokowane,punktA,punktB)
% Czy odcinek punktA-punktB przechodzi tylko przez wolne komorki?
    ilePunktow = max(2,ceil(norm(punktB-punktA)/(0.5*mapa.rozmiarWoksela)));
    probki = punktA + linspace(0,1,ilePunktow)'.*(punktB-punktA);
    wolne = ~any(zablokowane(swiatNaIndeks(mapa,probki)));
end

function zablokowana = trasaZablokowana(mapa,punktyTrasy,poz)
% Czy sciezka na najblizszych 15 m (pomijajac 1.2 m przy dronie) przechodzi
% przez zajeta komorke?
    zablokowana = false;
    if size(punktyTrasy,1) < 2, return; end
    [najblizszy,nrOdcinka] = najblizszyPunktTrasy(punktyTrasy,poz);
    punktyOdDrona = [najblizszy; punktyTrasy(nrOdcinka+1:end,:)];
    dlugosciOdcinkow = vecnorm(diff(punktyOdDrona),2,2);
    skumulowane = [0; cumsum(dlugosciOdcinkow)];
    probki = zeros(0,3);
    for k = 1:numel(dlugosciOdcinkow)
        if skumulowane(k) > 15, break; end
        ilePunktow  = max(2,ceil(dlugosciOdcinkow(k)/(0.5*mapa.rozmiarWoksela)));
        probki = [probki; punktyOdDrona(k,:) + linspace(0,1,ilePunktow)'.*(punktyOdDrona(k+1,:)-punktyOdDrona(k,:))]; %#ok<AGROW>
    end
    probki(vecnorm(probki-poz,2,2) < 1.2,:) = [];
    if isempty(probki), return; end
    zablokowana = any(mapa.zablokowane(swiatNaIndeks(mapa,probki)));
end

function [najblizszy,nrOdcinka] = najblizszyPunktTrasy(punktyTrasy,poz)
% Najblizszy punkt (najblizszy) na poczatkowych odcinkach sciezki i numer odcinka (nrOdcinka).
    ile = size(punktyTrasy,1);
    if ile < 2, najblizszy = punktyTrasy(1,:); nrOdcinka = 1; return; end
    ileOdcinkow  = min(ile-1,4);
    poczatki  = punktyTrasy(1:ileOdcinkow,:);  konce = punktyTrasy(2:ileOdcinkow+1,:);  wektory = konce - poczatki;
    parametr = min(1,max(0,sum((poz-poczatki).*wektory,2) ./ max(sum(wektory.^2,2),1e-9)));
    rzuty = poczatki + parametr.*wektory;
    [~,nrOdcinka] = min(vecnorm(rzuty-poz,2,2));
    najblizszy = rzuty(nrOdcinka,:);
end

function [marchewka,ileZostalo] = punktMarchewki(punktyTrasy,poz,dlugoscMarchewki)
% Punkt na sciezce w odleglosci dlugoscMarchewki przed dronem i dlugosc pozostalej sciezki.
    ile = size(punktyTrasy,1);
    if ile < 2
        marchewka = punktyTrasy(1,:);  ileZostalo = norm(marchewka-poz);  return;
    end
    [najblizszy,nrOdcinka] = najblizszyPunktTrasy(punktyTrasy,poz);
    punkty = [najblizszy; punktyTrasy(nrOdcinka+1:end,:)];
    dlugosciOdcinkow = vecnorm(diff(punkty),2,2);
    ileZostalo = sum(dlugosciOdcinkow);
    skumulowane = [0; cumsum(dlugosciOdcinkow)];
    if dlugoscMarchewki >= ileZostalo
        marchewka = punkty(end,:);
    else
        k = find(skumulowane > dlugoscMarchewki,1) - 1;
        marchewka = punkty(k,:) + (punkty(k+1,:)-punkty(k,:))*(dlugoscMarchewki-skumulowane(k))/max(dlugosciOdcinkow(k),1e-9);
    end
end

function [predkoscOdpychania,odlNajblizsza,odlNaWprost] = odpychanie3D(poz,punktySwiat,par,kierunekRuchu)
% Lokalne odpychanie 3D od biezacych ech lidaru (najblizsze echo w sektorze
% azymut x elewacja, suma wektorowa) + odleglosc do przeszkody na wprost.
    predkoscOdpychania = [0 0 0];  odlNajblizsza = inf;  odlNaWprost = inf;
    if isempty(punktySwiat), return; end
    wektory = punktySwiat - poz;  odleglosci = vecnorm(wektory,2,2);
    odlNajblizsza = min(odleglosci);
    normaKierunku = norm(kierunekRuchu);
    if normaKierunku > 0.1
        cosinusy = (wektory*(kierunekRuchu/normaKierunku)') ./ max(odleglosci,1e-6);
        wStozku = cosinusy > cosd(30);
        if any(wStozku), odlNaWprost = min(odleglosci(wStozku)); end
    end
    blisko = odleglosci < par.odlOdpychania;
    if ~any(blisko), return; end
    wektory = wektory(blisko,:);  odleglosci = odleglosci(blisko);
    liczbaAzymutow = 18;  liczbaElewacji = 6;
    azymut = atan2(wektory(:,2),wektory(:,1));
    elewacja = asin(max(-1,min(1,wektory(:,3)./odleglosci)));
    nrAzymutu = min(liczbaAzymutow,floor((azymut+pi)/(2*pi)*liczbaAzymutow)+1);
    nrElewacji = min(liczbaElewacji,floor((elewacja+pi/2)/pi*liczbaElewacji)+1);
    sektor  = nrAzymutu + (nrElewacji-1)*liczbaAzymutow;
    najblizszeWSektorze = accumarray(sektor,odleglosci,[liczbaAzymutow*liczbaElewacji 1],@min,inf);
    zajeteSektory = find(isfinite(najblizszeWSektorze));
    nrAzymutu = mod(zajeteSektory-1,liczbaAzymutow)+1;  nrElewacji = floor((zajeteSektory-1)/liczbaAzymutow)+1;
    azymutSrodka = -pi + (nrAzymutu-0.5)*2*pi/liczbaAzymutow;
    elewacjaSrodka = -pi/2 + (nrElewacji-0.5)*pi/liczbaElewacji;
    kierunki  = [cos(elewacjaSrodka).*cos(azymutSrodka) cos(elewacjaSrodka).*sin(azymutSrodka) sin(elewacjaSrodka)];
    odlSektorow = najblizszeWSektorze(zajeteSektory);
    wagi  = 1./max(odlSektorow-par.odlBezp,0.05) - 1/(par.odlOdpychania-par.odlBezp);
    predkoscOdpychania = -par.silaOdpychania * sum(kierunki.*wagi,1);
    norma = norm(predkoscOdpychania);
    if norma > par.predkoscMax, predkoscOdpychania = predkoscOdpychania/norma*par.predkoscMax; end
end

% ------------------------- WIZUALIZACJA 3D --------------------------------
function rysujScene3D(osie,scen,startPoz,celPoz)
% Rysuje podloze i przeszkody scenariusza w 3D (uklad ENU).
    hold(osie,"on");
    obszar = scen.obszar;  wys = scen.wysPrzeszkod;
    patch(osie,[obszar(1) obszar(2) obszar(2) obszar(1)],[obszar(3) obszar(3) obszar(4) obszar(4)],zeros(1,4),[0.45 0.65 0.45],"EdgeColor","none");
    kat = linspace(0,2*pi,40);
    for i = 1:size(scen.walce,1)
        walec = scen.walce(i,:);  cx = walec(1); cy = walec(2); r = walec(3); z0 = walec(4); z1 = walec(5);
        [X,Y,Z] = cylinder(r,40);
        surf(osie,X+cx,Y+cy,Z*(z1-z0)+z0,"FaceColor",[0.65 0.35 0.25],"EdgeColor","none");
        patch(osie,cx+r*cos(kat),cy+r*sin(kat),z1*ones(size(kat)),[0.65 0.35 0.25],"EdgeColor","none");
    end
    sciany = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    for i = 1:size(scen.bryly,1)
        bryla = scen.bryly(i,:);
        wierzcholki = [bryla(1) bryla(2) bryla(5); bryla(3) bryla(2) bryla(5); bryla(3) bryla(4) bryla(5); bryla(1) bryla(4) bryla(5); ...
             bryla(1) bryla(2) bryla(6); bryla(3) bryla(2) bryla(6); bryla(3) bryla(4) bryla(6); bryla(1) bryla(4) bryla(6)];
        kolor = jesliTo(bryla(5) > 0.1,[0.45 0.55 0.8],[0.55 0.55 0.62]);
        patch(osie,"Faces",sciany,"Vertices",wierzcholki,"FaceColor",kolor,"FaceAlpha",0.92, ...
            "EdgeColor",[0.3 0.3 0.35],"FaceLighting","flat");
    end
    plot3(osie,startPoz(1),startPoz(2),0.05,"gs","MarkerSize",10,"MarkerFaceColor","g");
    plot3(osie,[celPoz(1) celPoz(1)],[celPoz(2) celPoz(2)],[0 celPoz(3)],"r-","LineWidth",1.5);
    plot3(osie,celPoz(1),celPoz(2),celPoz(3),"rp","MarkerSize",14,"MarkerFaceColor","r");
    axis(osie,"equal");
    axis(osie,[obszar(1) obszar(2) obszar(3) obszar(4) 0 wys+2]);
    grid(osie,"on"); box(osie,"on");
    xlabel(osie,"x [m]"); ylabel(osie,"y [m]"); zlabel(osie,"z [m]");
    osie.Projection = "perspective";
    light(osie,"Position",[-1 -1 2],"Style","infinite");
    view(osie,-40,35);
end

function modelDrona = stworzCrazyflie(osie,wiz)
% Model Crazyflie 2.x (proceduralny, w metrach, srodek w (0,0,0), przod = +x):
% plytka, 4 ramiona na przekatnych, silniki, akumulator, smigla (obracane w
% ustawPozeCrazyflie). Opcjonalnie wczytuje plik STL.
    modelDrona.transformacja = hgtransform("Parent",osie);
    modelDrona.smigla = gobjects(0);  modelDrona.kierunekObrotu = [1 -1 1 -1];
    if strlength(wiz.plikSTL) > 0 && isfile(wiz.plikSTL)
        siatka = stlread(wiz.plikSTL);
        patch("Parent",modelDrona.transformacja,"Faces",siatka.ConnectivityList,"Vertices",siatka.Points*wiz.jednostkaSTL, ...
            "FaceColor",[0.2 0.2 0.25],"EdgeColor","none","FaceLighting","gouraud", ...
            "BackFaceLighting","lit");
        return;
    end
    ciemny  = [0.12 0.12 0.14];  metaliczny = [0.75 0.75 0.78];
    ramie = 0.0325;
    silniki = [ ramie  ramie; -ramie  ramie; -ramie -ramie;  ramie -ramie];
    dodajPudelko(modelDrona.transformacja,[0 0 0],[0.036 0.030 0.003],ciemny);
    dodajPudelko(modelDrona.transformacja,[0 0 -0.006],[0.022 0.012 0.007],[0.25 0.35 0.7]);
    dodajPudelko(modelDrona.transformacja,[0.014 0 0.003],[0.008 0.006 0.003],[1 0.45 0.1]);
    kat  = linspace(0,2*pi,20);
    lopatkaX  = 0.0115*(1+cos(kat));  lopatkaY = 0.0034*sin(kat);
    katOkregu = linspace(0,2*pi,30);
    for k = 1:4
        katRamienia = atan2(silniki(k,2),silniki(k,1));  dlugoscRamienia = norm(silniki(k,:));
        ramieTransf = hgtransform("Parent",modelDrona.transformacja,"Matrix",makehgtform("zrotate",katRamienia));
        dodajPudelko(ramieTransf,[dlugoscRamienia/2 0 0],[dlugoscRamienia 0.007 0.0025],ciemny);
        silnikTransf = hgtransform("Parent",modelDrona.transformacja,"Matrix",makehgtform("translate",[silniki(k,:) 0]));
        [X,Y,Z] = cylinder(0.0036,14);
        surface("Parent",silnikTransf,"XData",X,"YData",Y,"ZData",Z*0.016-0.008, ...
            "FaceColor",metaliczny,"EdgeColor","none");
        smiglo = hgtransform("Parent",silnikTransf);
        kolorSmigla = jesliTo(mod(k,2)==1,[0.92 0.92 0.95],[0.25 0.25 0.3]);
        for znak = [1 -1]
            patch("Parent",smiglo,"XData",znak*lopatkaX,"YData",znak*lopatkaY,"ZData",0.010*ones(size(lopatkaX)), ...
                "FaceColor",kolorSmigla,"EdgeColor","none","BackFaceLighting","lit");
        end
        patch("Parent",smiglo,"XData",0.0225*cos(katOkregu),"YData",0.0225*sin(katOkregu), ...
            "ZData",0.0102*ones(size(katOkregu)),"FaceColor",[0.7 0.85 1],"FaceAlpha",0.12, ...
            "EdgeColor",[0.5 0.6 0.8],"EdgeAlpha",0.3);
        modelDrona.smigla(k) = smiglo;
    end
end

function dodajPudelko(rodzic,srodek,rozmiar,kolor)
% Prostopadloscian o podanym srodku i rozmiarze jako obiekt patch.
    naroza = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
    sciany  = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch("Parent",rodzic,"Vertices",srodek + naroza.*rozmiar/2,"Faces",sciany,"FaceColor",kolor, ...
        "EdgeColor","none","FaceLighting","flat","BackFaceLighting","lit");
end

function ustawPozeCrazyflie(modelDrona,poz,kurs,skala,katSmigiel)
% Ustawia pozycje i kurs modelu (ENU) oraz obraca smigla. Bez przechylu.
    modelDrona.transformacja.Matrix = makehgtform("translate",poz) * makehgtform("zrotate",kurs) * ...
        makehgtform("scale",skala);
    for k = 1:numel(modelDrona.smigla)
        modelDrona.smigla(k).Matrix = makehgtform("zrotate",modelDrona.kierunekObrotu(k)*katSmigiel);
    end
end

function aktualizujKamere(osie,okno,poz,kurs,wiz)
% Kamera: "follow" - za dronem (z wygladzonym kursem), "overview" - caly obszar.
    persistent poprzedniTryb kursKamery
    if isempty(kursKamery), kursKamery = kurs; end
    tryb = okno.UserData.camMode;
    if tryb == "follow"
        roznica = atan2(sin(kurs-kursKamery),cos(kurs-kursKamery));
        kursKamery = kursKamery + 0.1*roznica;
        osie.CameraUpVector   = [0 0 1];
        osie.CameraTarget     = poz;
        osie.CameraPosition   = poz + [-wiz.kameraOdleglosc*cos(kursKamery) -wiz.kameraOdleglosc*sin(kursKamery) wiz.kameraWysokosc];
        osie.CameraViewAngle  = 50;
    elseif isempty(poprzedniTryb) || ~strcmp(poprzedniTryb,"overview")
        osie.CameraPositionMode = "auto"; osie.CameraTargetMode = "auto"; osie.CameraViewAngleMode = "auto";
        view(osie,-40,35);
    end
    poprzedniTryb = tryb;
end

function klawiszKamery(zrodlo,zdarzenie)
% Klawisz C przelacza kamere 3D: za dronem <-> caly obszar.
    if strcmpi(zdarzenie.Key,"c")
        if zrodlo.UserData.camMode == "follow"
            zrodlo.UserData.camMode = "overview";
        else
            zrodlo.UserData.camMode = "follow";
        end
    end
end

% ------------------------- POMOCNICZE -------------------------------------
function wynik = naUkladSceny(wektor)
% Nasz swiat (x wschod, y polnoc, z gora) -> NED sceny UAV Toolbox: [y x -z].
    wynik = [wektor(:,2) wektor(:,1) -wektor(:,3)];
end

function wynik = jesliTo(warunek,gdyPrawda,gdyFalsz)
    if warunek, wynik = gdyPrawda; else, wynik = gdyFalsz; end
end