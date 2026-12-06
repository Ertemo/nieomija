%% DRON Z LIDAREM 3D - PLANOWANIE SCIEZKI W 3 WYMIARACH + DYNAMIKA KWADROKOPTERA
% (UAV Toolbox), 5 SCENARIUSZY O ROSNACEJ TRUDNOSCI
%
% CO NOWEGO WZGLEDEM WERSJI 2D:
%  * Lidar 3D (360 st. w poziomie, +-50 st. w pionie). Przeszkody znane sa
%    WYLACZNIE z lidaru - dron buduje woksowa mape zajetosci (siatka 3D) i
%    planuje w niej sciezke w 3 wymiarach (fala BFS od celu + wygladzanie
%    "string pulling"). Nieznana przestrzen = wolna, plan jest aktualizowany
%    na biezaco, gdy lidar odkrywa nowe przeszkody.
%  * Realna dynamika kwadrokoptera: regulator predkosci -> zadane
%    przyspieszenie -> zadany przechyl/pochylenie -> dynamika postawy 2. rzedu
%    (opoznienie), ciag ograniczony (stosunek ciag/ciezar), limit kata
%    przechylu, opor aerodynamiczny i wiatr z porywami. Model Crazyflie w
%    wizualizacji pochyla sie dokladnie wg stanu dynamiki, a lidar jest
%    obracany razem z dronem (przechyly wplywaja na skan).
%  * Przeszkody 3D: kolumny, zawieszone bloki, niskie bloki (mozna przelecic
%    nad nimi), sciany z oknami na roznych wysokosciach, tunel, pulapka U z
%    oknem.
%
% SCENARIUSZE (wybierz scenarioId ponizej):
%   1 - latwy:           kolumny, niski blok (nad), zawieszony blok (pod)
%   2 - sredni:          kolumny + sciana z jednym duzym oknem (7x6 m)
%   3 - trudny:          trzy bramy (6x5 m) na roznych wysokosciach i pozycjach
%   4 - bardzo trudny:   tunel 5x8 m, slalom kolumn, trzy ciasniejsze bramy
%   5 - ekstremalny:     pulapka U z oknem w tylnej scianie, sciana z oknem
%                        5x5 m, zygzak, zawieszone bloki
%
% Klawisz C przelacza kamere: za dronem / caly obszar.
% Wymagania: MATLAB z UAV Toolbox. Skrypt sam wykrywa ENU/NED i kalibruje osie
% (wraz z testem przechylow, ktory sprawdza konwencje orientacji).
%
% JAK CZYTAC TEN SKRYPT:
% 1. Najpierw wybierany jest scenariusz i ustawiane sa parametry lotu.
% 2. Program sprawdza, jak MATLAB interpretuje osie sceny i lidaru.
% 3. Tworzona jest scena, dron, lidar oraz okna z wizualizacja.
% 4. W kazdym kroku lidar dodaje wykryte przeszkody do mapy 3D.
% 5. Planer szuka drogi, a regulator i model fizyki poruszaja dronem.
% 6. Na koncu program podaje wynik i rysuje wykresy lotu.
%
% WAZNE: to jest symulacja komputerowa, a nie program do bezposredniego
% sterowania prawdziwym dronem.

clear all; close all; clc;

%% ------------------------- WYBOR SCENARIUSZA ----------------------------
scenarioId = 5;     % 1..5, albo 0 = okno wyboru
nScn  = 5;
names = arrayfun(@(k) getScenario(k).name, 1:nScn, "UniformOutput", false);
if scenarioId == 0
    [sel,ok] = listdlg("PromptString","Wybierz scenariusz:", ...
        "SelectionMode","single","ListString",cellstr([names{:}]),"ListSize",[460 130]);
    if ~ok, return; end
    scenarioId = sel;
end
scn = getScenario(scenarioId);
fprintf("Scenariusz %d: %s\n",scenarioId,scn.name);

%% ------------------------- PARAMETRY ------------------------------------
p.dt      = 0.1;        % krok symulacji sceny/lidaru/sterowania [s]
p.dtPhys  = 0.01;       % krok calkowania dynamiki [s]
p.tMax    = scn.tMax;   % maks. czas lotu [s]

% --- dynamika kwadrokoptera ---
p.g         = 9.81;
p.twr       = 2.2;              % stosunek ciag/ciezar (maks. ciag = twr*m*g)
p.maxTilt   = deg2rad(35);      % maks. kat przechylu/pochylenia [rad]
p.attWn     = 16;               % pulsacja wlasna petli postawy [rad/s] (opoznienie przechylu)
p.attZeta   = 0.8;              % tlumienie petli postawy
p.kv        = 2.5;              % wzmocnienie regulatora predkosci [1/s]
p.kDrag     = 0.3;              % liniowy opor aerodynamiczny [1/s]
p.dragEst   = 0.7;              % jaka czesc oporu regulator kompensuje (model niedokladny)
p.yawK      = 2.0;              % wzmocnienie petli kursu
p.yawRateMax= 1.5;              % maks. predkosc katowa kursu [rad/s]
p.windMean  = [0.6 -0.4 0];     % staly wiatr [m/s] (ENU)
p.gustSigma = 0.5;              % intensywnosc porywow [m/s]
p.gustTau   = 3;                % stala czasowa porywow [s]

% --- ograniczenia lotu ---
p.vMax    = 4;      % maks. predkosc pozioma [m/s]
p.vzMax   = 2;      % maks. predkosc pionowa [m/s]
p.vMin    = 0.5;    % minimalna predkosc przy hamowaniu [m/s]
p.goalTol = 1.0;    % promien dolotu do celu [m]
p.crashR  = 0.3;    % odleglosc srodka drona od powierzchni uznawana za kolizje [m]
p.droneR  = 0.35;   % promien drona uzywany do inflacji przeszkod w mapie [m]

% --- lidar 3D ---
p.lidarRange = 35;          % zasieg [m]
p.lidarAz    = 2;           % rozdzielczosc azymutu [deg]
p.lidarEl    = [-50 50];    % zakres elewacji [deg]
p.lidarElRes = 5;           % rozdzielczosc elewacji [deg]
p.groundClear = 1.0;        % ignoruj echa nizej niz ta wysokosc [m] (podloze)
p.minRng      = 0.5;        % ignoruj echa blizej niz to [m] (m.in. wlasna obudowa)

% --- mapa woksowa i planer 3D ---
p.gres        = 0.5;    % rozmiar woksela [m] (1.0 = szybciej, ale gorzej w waskich oknach)
p.margin      = 0.45;   % zapas bezpieczenstwa ponad promien drona [m]
p.zLo         = 1.5;    % minimalna wysokosc lotu [m]
p.replanEvery = 2.0;    % planowanie cykliczne co [s]
p.replanMin   = 0.5;    % min. odstep miedzy planami wymuszonymi zablokowaniem sciezki [s]
p.lookahead   = 2.5;    % odleglosc "marchewki" na sciezce przed dronem [m]

% --- lokalne odpychanie od biezacych ech lidaru (warstwa bezpieczenstwa) ---
p.dRep  = 1.5;          % zasieg odpychania [m]
p.dSafe = 0.4;          % odleglosc, przy ktorej odpychanie gwaltownie rosnie [m]
p.kRep  = 0.15;         % sila odpychania
p.dStop = 0.8;          % margines dla dynamicznego hamowania [m]

% --- utkniecie ---
p.stuckT    = 12;       % jesli przez tyle sekund dron przesunal sie mniej niz stuckDist...
p.stuckDist = 1.5;      % ...[m], przelacz planer na mniejsza inflacje przeszkod
p.relaxT    = 20;       % jak dlugo uzywac mniejszej inflacji [s]

% --- wizualizacja 3D ---
viz.mode3D     = "crazyflie";  % "crazyflie" = wlasny widok 3D, "scenario" = show3D z UAV Toolbox
viz.droneScale = 8;            % powiekszenie modelu Crazyflie (9 cm bylby niewidoczny)
viz.camera     = "follow";     % "follow" = za dronem, "overview" = caly obszar (klawisz C)
viz.camDist    = 10;           % odleglosc kamery za dronem [m]
viz.camHeight  = 4;            % wysokosc kamery nad dronem [m]
viz.drawEvery  = 2;            % rysuj co N krokow symulacji
viz.stlFile    = "";           % opcjonalnie: plik STL Crazyflie
viz.stlUnit    = 0.001;        % jednostka STL -> metry

startPos = scn.start;
goalPos  = scn.goal;

%% ------------------------- KALIBRACJA UKLADOW ---------------------------
flipMeshZ = false;   % true tylko, gdy w NED przeszkody wychodza pod ziemie
[swapXY,lm,calErr,valErr] = calibrateFrames(p,flipMeshZ);
fprintf("Kalibracja: swapXY meshy = %d, lidar: przod=x%d (%+d), lewo=x%d (%+d), gora=x3 (%+d)\n", ...
    swapXY,lm(1),lm(3),lm(2),lm(4),lm(5));
fprintf("  blad dopasowania lidaru do przeszkod (60. percentyl): %.2f m\n",calErr);
fprintf("  walidacja: yaw=90deg %.2f m, yaw=45deg %.2f m, przechyly+yaw %.2f m\n",valErr(1),valErr(2),valErr(3));
if calErr > 0.5 || any(valErr > 0.7)
    warning("Dopasowanie lidaru do przeszkod jest slabe - sprawdz konwencje osi/orientacji.");
end

%% ------------------------- SCENARIUSZ -----------------------------------
[scene,plat,lidar,isNED] = buildScene(p,scn,startPos,swapXY,flipMeshZ);
fprintf("Uklad sceny: %s\n",ternary(isNED,"NED","ENU"));

%% ------------------------- WIZUALIZACJA ---------------------------------
fig = figure("Name",sprintf("Dron + lidar 3D - scenariusz %d",scenarioId),"Position",[40 40 1500 760]);
fig.UserData = struct("camMode",viz.camera);
fig.KeyPressFcn = @camKeyPress;
tl  = tiledlayout(fig,2,3,"TileSpacing","compact");

ax3 = nexttile(tl,1,[2 2]);
if viz.mode3D == "crazyflie"
    drawScene3D(ax3,scn,startPos,goalPos);
    cf      = createCrazyflie(ax3,viz);
    hTrail3 = plot3(ax3,startPos(1),startPos(2),startPos(3),"-","Color",[0.1 0.3 0.9],"LineWidth",1.5);
    hPlan3  = plot3(ax3,nan,nan,nan,"m--","LineWidth",1.2);
    hLid3   = plot3(ax3,nan,nan,nan,".","Color",[1 0.35 0],"MarkerSize",5);
    setCrazyfliePose(cf,startPos,atan2(goalPos(2)-startPos(2),goalPos(1)-startPos(1)),0,0,viz.droneScale,0);
    title(ax3,sprintf("3D (Crazyflie) - %s   [C = zmiana kamery]",scn.name));
else
    show3D(scene,"Parent",ax3);
    view(ax3,-40,35); title(ax3,sprintf("Scena 3D - %s",scn.name));
end

ax2 = nexttile(tl,3); hold(ax2,"on"); axis(ax2,"equal");
axis(ax2,scn.area); grid(ax2,"on");
xlabel(ax2,"x [m]"); ylabel(ax2,"y [m]");
th = linspace(0,2*pi,60);
for i = 1:size(scn.cyl,1)
    c = scn.cyl(i,:);  col = ternary(c(4) > 0.1,[0.5 0.6 0.9],[0.8 0.5 0.4]);
    fill(ax2,c(1)+c(3)*cos(th),c(2)+c(3)*sin(th),col,"FaceAlpha",0.4);
end
for i = 1:size(scn.box,1)
    b = scn.box(i,:);  col = ternary(b(5) > 0.1,[0.5 0.6 0.9],[0.6 0.6 0.65]);
    fill(ax2,[b(1) b(3) b(3) b(1)],[b(2) b(2) b(4) b(4)],col,"FaceAlpha",0.4);
end
hStart = plot(ax2,startPos(1),startPos(2),"gs","MarkerSize",10,"MarkerFaceColor","g");
hGoal  = plot(ax2,goalPos(1),goalPos(2),"rp","MarkerSize",14,"MarkerFaceColor","r");
hHits  = plot(ax2,nan,nan,".","Color",[0.9 0.4 0],"MarkerSize",4);
hPlan2 = plot(ax2,nan,nan,"m--","LineWidth",1.2);
hPath  = plot(ax2,nan,nan,"b-","LineWidth",1.5);
hUav   = plot(ax2,startPos(1),startPos(2),"bo","MarkerFaceColor","b");
legend(ax2,[hStart hGoal hHits hPlan2 hPath hUav], ...
    ["Start" "Cel" "Mapa z lidaru" "Plan" "Trajektoria" "Dron"],"Location","northwest","AutoUpdate","off");
title(ax2,"Mapa 2D (niebieskie = bloki zawieszone nad ziemia)");

axAtt = nexttile(tl,6); hold(axAtt,"on"); grid(axAtt,"on");
hRoll  = plot(axAtt,nan,nan,"-","LineWidth",1.2);
hPitch = plot(axAtt,nan,nan,"-","LineWidth",1.2);
yline(axAtt,rad2deg(p.maxTilt),"k:"); yline(axAtt,-rad2deg(p.maxTilt),"k:");
xlabel(axAtt,"t [s]"); ylabel(axAtt,"[deg]"); title(axAtt,"Przechyly drona (dynamika)");
legend(axAtt,[hRoll hPitch],["roll" "pitch"],"Location","northwest","AutoUpdate","off");

%% ------------------------- PETLA SYMULACJI ------------------------------
setup(scene);
rng(1);

pos = startPos;  vel = [0 0 0];  acc = [0 0 0];
att = [0 0 atan2(goalPos(2)-pos(2),goalPos(1)-pos(1))];   % [roll pitch yaw]
attRate = [0 0];  gust = [0 0 0];  thrustAcc = p.g;  spinAng = 0;

map = createMap(scn,p);
wp  = [startPos; goalPos];            % biezaca sciezka (waypointy)
tPlan = -inf;  relaxUntil = -inf;  nPlan = 0;  nFailRow = 0;  nStuck = 0;
ptsW = zeros(0,3);  allHits = zeros(0,2);
pathLog = pos;  tLog = [];  dminLog = [];  clLog = [];  attLog = zeros(0,2);  spdLog = [];
posHist = pos;  Nst = round(p.stuckT/p.dt);
stepIdx = 0;  reached = false;  crashed = false;

while scene.CurrentTime < p.tMax
    % --- ustaw dron (pelna orientacja: przechyly + kurs) i przesun symulacje ---
    R = rotZYX(att);
    move(plat,[toScn(pos,isNED) toScn(vel,isNED) toScn(acc,isNED) attitudeQuat(R,isNED) 0 0 0]);
    advance(scene);
    updateSensors(scene);
    t = scene.CurrentTime;

    % --- lidar -> punkty swiata -> mapa woksowa ---
    [isUpdated,~,pc] = read(lidar);
    if isUpdated && ~isempty(pc)
        pts = reshape(pc.Location,[],3);
        pts(any(~isfinite(pts),2),:) = [];
        pts(vecnorm(pts,2,2) < p.minRng,:) = [];
        ptsW = ptsToWorld(pts,pos,R,lm);              % uwzglednia przechyly drona
        ptsW(ptsW(:,3) < p.groundClear,:) = [];
        [map,newXY] = mapUpdate(map,ptsW);
        allHits = [allHits; newXY]; %#ok<AGROW>
    end

    % --- planowanie sciezki 3D (cyklicznie lub gdy sciezka zablokowana) ---
    needPlan = (t - tPlan >= p.replanEvery) || ...
               (t - tPlan >= p.replanMin && pathBlocked(map,wp,pos));
    if needPlan
        [newWp,okPlan] = planPath3D(map,pos,goalPos,t < relaxUntil);
        tPlan = t;
        if okPlan
            wp = newWp;  nPlan = nPlan + 1;  nFailRow = 0;
        else
            wp = pos;  nFailRow = nFailRow + 1;       % brak drogi: zawis
            if nFailRow >= 3
                map = mapClear(map);  nFailRow = 0;   % zapomnij mape (np. falszywe echa)
                fprintf("  t=%.0f s: brak drogi do celu - czyszcze mape i skanuje od nowa\n",t);
            end
        end
    end

    % --- sledzenie sciezki: "marchewka" + hamowanie z uwzglednieniem dynamiki ---
    [~,sP] = pathNearest(wp,pos);
    if sP > 1, wp = wp(sP:end,:); end
    [carrot,remain,tc] = pathCarrot(wp,pos,p.lookahead);
    dirC  = carrot - pos;
    vWant = min(p.vMax,0.7*remain+0.3) * (0.45 + 0.55*max(tc,0));   % zwalnia w zakretach i przy celu
    vPath = dirC / max(norm(dirC),1e-6) * vWant;
    [vRep,dNear,dFront] = repulsion3D(pos,ptsW,p,vPath);
    vDes  = vPath + vRep;
    aBr   = 0.5 * p.g * tan(p.maxTilt);                              % realne hamowanie ogranicza przechyl
    vCap  = p.vMin + sqrt(max(0,2*aBr*(dFront - p.dStop)));
    vh = norm(vDes(1:2));  capH = min(p.vMax,vCap);
    if vh > capH, vDes(1:2) = vDes(1:2) / vh * capH; end
    vDes(3) = min(max(vDes(3),-p.vzMax),p.vzMax);
    if norm(vDes(1:2)) > 0.5, yawDes = atan2(vDes(2),vDes(1)); else, yawDes = att(3); end

    % --- dynamika kwadrokoptera (wiatr + porywy) ---
    gust = gust + (-gust/p.gustTau)*p.dt + p.gustSigma*sqrt(2*p.dt/p.gustTau)*randn(1,3).*[1 1 0.3];
    wind = p.windMean + gust;
    [pos,vel,att,attRate,acc,thrustAcc] = stepDynamics(pos,vel,att,attRate,vDes,yawDes,wind,p);

    % --- wykrywanie utkniecia ---
    posHist(end+1,:) = pos; %#ok<SAGROW>
    if size(posHist,1) > Nst && t > relaxUntil
        if norm(pos - posHist(end-Nst+1,:)) < p.stuckDist && norm(pos - goalPos) > 3*p.goalTol
            relaxUntil = t + p.relaxT;  nStuck = nStuck + 1;  tPlan = -inf;  posHist = pos;
            fprintf("  t=%.0f s: dron utknal w (%.1f, %.1f, %.1f) - planowanie z mniejsza inflacja (proba %d)\n", ...
                t,pos(1),pos(2),pos(3),nStuck);
        end
    end

    % --- log ---
    cl = truthClear(pos,scn);
    pathLog(end+1,:) = pos;                       %#ok<SAGROW>
    tLog(end+1)      = t;                         %#ok<SAGROW>
    dminLog(end+1)   = dNear;                     %#ok<SAGROW>
    clLog(end+1)     = cl;                        %#ok<SAGROW>
    attLog(end+1,:)  = rad2deg(att(1:2));         %#ok<SAGROW>
    spdLog(end+1)    = norm(vel);                 %#ok<SAGROW>

    % --- rysowanie ---
    stepIdx = stepIdx + 1;
    spinAng = spinAng + 0.8 + 1.2*sqrt(max(thrustAcc,0)/p.g);
    if mod(stepIdx,viz.drawEvery) == 0
        if viz.mode3D == "crazyflie"
            setCrazyfliePose(cf,pos,att(3),att(2),att(1),viz.droneScale,spinAng);
            set(hTrail3,"XData",pathLog(:,1),"YData",pathLog(:,2),"ZData",pathLog(:,3));
            set(hPlan3,"XData",[pos(1); wp(:,1)],"YData",[pos(2); wp(:,2)],"ZData",[pos(3); wp(:,3)]);
            if ~isempty(ptsW)
                set(hLid3,"XData",ptsW(:,1),"YData",ptsW(:,2),"ZData",ptsW(:,3));
            end
            updateCamera(ax3,fig,pos,att(3),viz);
        else
            show3D(scene,"Time",t,"FastUpdate",true,"Parent",ax3);
        end
        set(hHits,"XData",allHits(:,1),"YData",allHits(:,2));
        set(hPlan2,"XData",[pos(1); wp(:,1)],"YData",[pos(2); wp(:,2)]);
        set(hPath,"XData",pathLog(2:end,1),"YData",pathLog(2:end,2));
        set(hUav,"XData",pos(1),"YData",pos(2));
        set(hRoll,"XData",tLog,"YData",attLog(:,1));
        set(hPitch,"XData",tLog,"YData",attLog(:,2));
        title(ax2,sprintf("t=%.1f s  v=%.1f m/s  z=%.1f m  roll=%.0f  pitch=%.0f deg", ...
            t,norm(vel),pos(3),attLog(end,1),attLog(end,2)));
        drawnow limitrate;
    end

    % --- warunki konca ---
    if cl < p.crashR, crashed = true; break; end
    if norm(pos - goalPos) < p.goalTol, reached = true; break; end
end

% --- ostatnia klatka ---
if viz.mode3D == "crazyflie"
    setCrazyfliePose(cf,pos,att(3),att(2),att(1),viz.droneScale,spinAng);
    set(hTrail3,"XData",pathLog(:,1),"YData",pathLog(:,2),"ZData",pathLog(:,3));
end
set(hHits,"XData",allHits(:,1),"YData",allHits(:,2));
set(hPath,"XData",pathLog(2:end,1),"YData",pathLog(2:end,2));
set(hUav,"XData",pos(1),"YData",pos(2));
drawnow;

%% ------------------------- PODSUMOWANIE ---------------------------------
len = sum(vecnorm(diff(pathLog),2,2));
if reached
    fprintf("Scenariusz %d: cel osiagniety po %.1f s. Droga %.0f m, planow: %d, utkniec: %d.\n", ...
        scenarioId,tLog(end),len,nPlan,nStuck);
    fprintf("  min. odleglosc od przeszkody (prawda): %.2f m, maks. przechyl %.0f deg, maks. pochylenie %.0f deg\n", ...
        min(clLog),max(abs(attLog(:,1))),max(abs(attLog(:,2))));
elseif crashed
    fprintf("KOLIZJA w t = %.1f s, pozycja (%.1f, %.1f, %.1f), odleglosc do przeszkody %.2f m.\n", ...
        tLog(end),pos(1),pos(2),pos(3),clLog(end));
    fprintf("  Sprobuj zwiekszyc p.margin lub zmniejszyc p.vMax / p.lookahead.\n");
else
    fprintf("Nie dolecial do celu w czasie %.0f s (planow: %d, utkniec: %d).\n",p.tMax,nPlan,nStuck);
end

figure("Name","Wyniki lotu","Position",[100 80 900 760]);
subplot(3,1,1);
plot(tLog,clLog,"LineWidth",1.5); hold on; plot(tLog,min(dminLog,10),"--");
yline(p.crashR,"r--","prog kolizji"); grid on; ylim([0 10]);
ylabel("[m]"); legend("odleglosc do przeszkody (prawda)","najblizsze echo lidaru","Location","northeast");
title("Odleglosc do najblizszej przeszkody");
subplot(3,1,2);
plot(tLog,attLog(:,1),"LineWidth",1.2); hold on; plot(tLog,attLog(:,2),"LineWidth",1.2);
yline(rad2deg(p.maxTilt),"k:"); yline(-rad2deg(p.maxTilt),"k:"); grid on;
ylabel("[deg]"); legend("roll","pitch","Location","northeast"); title("Przechyly (dynamika drona)");
subplot(3,1,3);
yyaxis left;  plot(tLog,spdLog,"LineWidth",1.2); ylabel("predkosc [m/s]");
yyaxis right; plot(tLog,pathLog(2:end,3),"LineWidth",1.2); ylabel("wysokosc [m]");
grid on; xlabel("t [s]"); title("Predkosc i wysokosc");

%% ======================== FUNKCJE LOKALNE ================================

% ------------------------------ SCENARIUSZE -------------------------------
function B = wallX(x0,x1,y0,y1,H,win)
% PO CO: Buduje pionowa sciane ustawiona wzdluz osi X, ale zostawia w niej okno.
% WEJSCIE: x0/x1 - lewa i prawa granica sciany; y0/y1 - jej grubosc;
%          H - wysokosc; win = [xa xb za zb] - granice otworu.
% WYJSCIE: B - cztery prostopadlosciany, ktore razem tworza sciane z dziura.
% JAK: Zamiast rysowac jedna pelna sciane, funkcja sklada ja z czterech
%      kawalkow: po lewej, po prawej, pod oknem i nad oknem.
% Sciana wzdluz osi x (grubosc y0..y1, wysokosc H) z oknem win = [xa xb za zb].
    B = [x0 y0 win(1) y1 0 H; ...
         win(2) y0 x1 y1 0 H; ...
         win(1) y0 win(2) y1 0 win(3); ...
         win(1) y0 win(2) y1 win(4) H];
end

function B = wallY(x0,x1,y0,y1,H,win)
% PO CO: Buduje pionowa sciane wzdluz osi Y z prostokatnym oknem.
% WEJSCIE: x0/x1 - grubosc sciany; y0/y1 - jej poczatek i koniec;
%          H - wysokosc; win = [ya yb za zb] - polozenie okna.
% WYJSCIE: B - cztery prostopadlosciany tworzace sciane z otworem.
% JAK: Dzieli sciane na cztery czesci, aby srodek pozostal pusty i dron
%      mogl przeleciec przez okno.
% Sciana wzdluz osi y (grubosc x0..x1, wysokosc H) z oknem win = [ya yb za zb].
    B = [x0 y0 x1 win(1) 0 H; ...
         x0 win(2) x1 y1 0 H; ...
         x0 win(1) x1 win(2) 0 win(3); ...
         x0 win(1) x1 win(2) win(4) H];
end

function scn = getScenario(id)
% PO CO: Zwraca komplet danych opisujacych wybrany tor przeszkod.
% WEJSCIE: id - numer scenariusza od 1 do 5.
% WYJSCIE: scn - struktura z nazwa, startem, celem, granicami obszaru,
%         limitem wysokosci i czasu oraz lista walcow i blokow.
% JAK: Instrukcja switch wybiera odpowiedni zestaw przeszkod. Wspolrzedne
%      blokow maja postac [x0 y0 x1 y1 z0 z1], a walcow [x y r z0 z1].
% Przeszkody: cyl = [x y r z0 z1] (walce pionowe), box = [x0 y0 x1 y1 z0 z1].
% start/goal = [x y z]; zMax = sufit lotu dla planera.
    scn.obsH = 20;
    switch id
        case 1
            scn.name  = "1: latwy - kolumny, niski blok (nad), blok zawieszony (pod)";
            scn.start = [0 0 3];  scn.goal = [50 50 6];
            scn.area  = [-10 65 -10 65];  scn.zMax = 14;  scn.tMax = 150;
            scn.cyl = [22 20 3 0 20; 30 40 2.5 0 20];
            scn.box = [34 22 40 30 0 20; ...
                       10 30 16 36 0 8;  ...      % niski blok: mozna przelecic nad nim
                       42 40 44 56 0 20; ...
                       20 5 28 11 6 20];          % zawieszony: mozna pod nim
        case 2
            scn.name  = "2: sredni - sciana z oknem 7x6 m";
            scn.start = [0 0 3];  scn.goal = [45 78 6];
            scn.area  = [-10 70 -10 90];  scn.zMax = 14;  scn.tMax = 200;
            scn.cyl = [14 10 3 0 20; 26 20 3.5 0 20; 10 30 3 0 20; 46 14 3 0 20; 40 30 4 0 20];
            scn.box = [wallX(-10,70,42,44,20,[28 35 3 9]); ...
                       8 60 16 68 0 20; 40 58 46 66 0 20; 28 68 36 72 8 20];
        case 3
            scn.name  = "3: trudny - trzy bramy 6x5 m na roznych wysokosciach";
            scn.start = [0 0 3];  scn.goal = [48 92 7];
            scn.area  = [-10 60 -10 100];  scn.zMax = 16;  scn.tMax = 280;
            scn.cyl = [24 10 3 0 20; 5 38 3 0 20; 28 38 3.5 0 20; 18 62 3 0 20; ...
                       42 64 3 0 20; 50 86 3 0 20];
            scn.box = [wallX(-10,60,25,26,20,[8 14 2.5 8]);  ...   % niska brama po lewej
                       wallX(-10,60,50,51,20,[40 46 9 14]);  ...   % wysoka brama po prawej
                       wallX(-10,60,75,76,20,[18 24 3 8]);   ...   % niska brama po lewej
                       22 55 36 57 5 20];                          % belka zawieszona
        case 4
            scn.name  = "4: bardzo trudny - tunel, slalom i ciasne bramy 5x4.5 m";
            scn.start = [5 0 3];  scn.goal = [40 100 6];
            scn.area  = [-10 70 -10 110];  scn.zMax = 16;  scn.tMax = 350;
            scn.cyl = [20 48 3 0 20; 38 52 3 0 20; 10 58 2.5 0 20; 30 60 3 0 20; 50 56 3 0 20];
            scn.box = [-10 22 28 40 0 20; 33 22 70 40 0 20; 28 22 33 40 8 20; ...  % tunel 5x8 m
                       wallX(-10,70,66,67,20,[44 49 3 7.5]); ...
                       wallX(-10,70,78,79,20,[16 21 9 13.5]); ...
                       wallX(-10,70,90,91,20,[30 35 4 8.5])];
        case 5
            scn.name  = "5: ekstremalny - pulapka U z oknem, sciana z oknem 5x5 m, zygzak";
            scn.start = [0 0 3];  scn.goal = [90 90 8];
            scn.area  = [-10 100 -10 100];  scn.zMax = 16;  scn.tMax = 450;
            scn.cyl = [20 25 3 0 20; 25 60 3 0 20; 70 20 3 0 20; 85 45 3 0 20; ...
                       40 72 3 0 20; 75 92 3 0 20];
            scn.box = [wallY(58,61,30,60,20,[42 48 4 9]); ...      % tylna sciana U z oknem
                       38 57 61 60 0 20; 38 30 61 33 0 20; ...     % boki U (wlot od strony startu)
                       62 68 100 70 0 20; ...                      % zygzak
                       wallX(-10,100,80,82,20,[40 45 4 9]); ...    % sciana przez caly obszar z oknem
                       4 40 12 52 0 20; 48 10 56 18 7 20; 60 86 68 94 9 20];
        otherwise
            error("Nieznany scenariusz: %d",id);
    end
end

function cs = calScenario()
% PO CO: Tworzy mala, znana scene uzywana tylko do sprawdzenia osi lidaru.
% WEJSCIE: Brak.
% WYJSCIE: cs - przeszkody i pozycja drona do testu kalibracyjnego.
% JAK: Poniewaz polozenie przeszkod jest znane, mozna sprawdzic, czy punkty
%      lidaru po przeliczeniu trafiaja w ich rzeczywiste powierzchnie.
% Scena kalibracyjna: wysokie przeszkody o znanym polozeniu (dron na wys. 5 m).
    cs.area = [-10 65 -10 65];
    cs.cyl  = [22 20 3 0 20; 30 40 2.5 0 20];
    cs.box  = [34 22 40 30 0 20; 10 30 16 36 0 20];
    cs.calPos = [20 30 5];
end

function [scene,plat,lidar,isNED] = buildScene(p,scn,startPos,swapXY,flipMeshZ)
% PO CO: Tworzy srodowisko symulacji, platforme drona i czujnik lidar 3D.
% WEJSCIE: p - parametry symulacji; scn - opis przeszkod; startPos - start;
%          swapXY/flipMeshZ - poprawki osi potrzebne w niektorych wersjach MATLAB-a.
% WYJSCIE: scene - scena UAV Toolbox; plat - obiekt drona; lidar - czujnik;
%          isNED - informacja, czy scena uzywa ukladu NED zamiast ENU.
% JAK: Najpierw probuje utworzyc scene w ENU. Gdy dana wersja tego nie
%      obsluguje, przechodzi na NED. Potem dodaje podloze, walce i bloki,
%      tworzy drona oraz montuje na nim generator chmury punktow lidaru.
% Buduje scene, drona i lidar 3D. Wykrywa ENU/NED (starsze wydania = NED).
    try
        scene = uavScenario("UpdateRate",1/p.dt,"StopTime",p.tMax, ...
            "ReferenceLocation",[0 0 0],"ReferenceFrame","ENU");
        isNED = false;
    catch
        scene = uavScenario("UpdateRate",1/p.dt,"StopTime",p.tMax, ...
            "ReferenceLocation",[0 0 0]);
        isNED = true;
    end
    sw = swapXY && isNED;
    mz = @(z) ternary(flipMeshZ && isNED, -z, z);
    xy = @(P) P(:, ternary(sw,[2 1],[1 2]));

    a = scn.area;
    addMesh(scene,"polygon",{xy([a(1) a(3); a(2) a(3); a(2) a(4); a(1) a(4)]),mz([-0.1 0])},[0.45 0.65 0.45]);
    for i = 1:size(scn.cyl,1)
        c = scn.cyl(i,:);
        addMesh(scene,"cylinder",{[xy(c(1:2)) c(3)],mz(c(4:5))},[0.6 0.3 0.2]);
    end
    for i = 1:size(scn.box,1)
        b = scn.box(i,:);
        V = [b(1) b(2); b(3) b(2); b(3) b(4); b(1) b(4)];
        addMesh(scene,"polygon",{xy(V),mz(b([5 6]))},[0.5 0.5 0.55]);
    end

    plat = uavPlatform("UAV",scene,"InitialPosition",toScn(startPos,isNED));
    % mala obudowa, zeby lidar (teraz ze skanem w dol) nie "widzial" wlasnego drona
    updateMesh(plat,"quadrotor",{0.5},[1 0 0],eul2tform([0 0 0]));

    % lidar 3D: 360 st. w poziomie, szeroki zakres w pionie
    lidarModel = uavLidarPointCloudGenerator( ...
        "AzimuthResolution",p.lidarAz, ...
        "ElevationLimits",p.lidarEl, ...
        "ElevationResolution",p.lidarElRes, ...
        "MaxRange",p.lidarRange, ...
        "UpdateRate",1/p.dt, ...
        "HasOrganizedOutput",false);
    lidar = uavSensor("Lidar",plat,lidarModel,"MountingLocation",toScn([0 0 0.2],isNED));
end

% ------------------------- ORIENTACJA I UKLADY ----------------------------
function R = rotZYX(att)
% PO CO: Zamienia trzy katy drona na macierz obrotu 3x3.
% WEJSCIE: att = [roll pitch yaw] w radianach.
% WYJSCIE: R - macierz, ktora obraca wektory z ukladu drona do ukladu swiata.
% JAK: Tworzy osobny obrot wokol X, Y i Z, a potem sklada je w kolejnosci
%      yaw * pitch * roll. Dzieki temu uwzgledniane sa wszystkie przechyly.
% att = [roll pitch yaw] -> macierz obrotu cialo(przod-lewo-gora) -> ENU, R = Rz*Ry*Rx.
    r = att(1); q = att(2); y = att(3);
    Rx = [1 0 0; 0 cos(r) -sin(r); 0 sin(r) cos(r)];
    Ry = [cos(q) 0 sin(q); 0 1 0; -sin(q) 0 cos(q)];
    Rz = [cos(y) -sin(y) 0; sin(y) cos(y) 0; 0 0 1];
    R = Rz*Ry*Rx;
end

function q = attitudeQuat(R,isNED)
% PO CO: Przygotowuje orientacje drona w formacie wymaganym przez UAV Toolbox.
% WEJSCIE: R - macierz obrotu; isNED - czy scena korzysta z ukladu NED.
% WYJSCIE: q - kwaternion [w x y z], czyli cztery liczby opisujace obrot.
% JAK: Dla NED najpierw przelicza osie z konwencji ENU, a nastepnie zamienia
%      macierz obrotu na kwaternion funkcja rot2quat.
% Kwaternion [w x y z] orientacji dla move(). W NED: cialo FRD -> NED.
    if isNED
        R = [0 1 0; 1 0 0; 0 0 -1] * R * diag([1 -1 -1]);
    end
    q = rot2quat(R);
end

function q = rot2quat(R)
% PO CO: Zamienia macierz obrotu 3x3 na cztery liczby - kwaternion.
% WEJSCIE: R - macierz opisujaca obrot.
% WYJSCIE: q = [w x y z] - znormalizowany kwaternion.
% JAK: Wybiera wzor zaleznie od najwiekszego elementu macierzy, aby uniknac
%      niestabilnych obliczen. Na koncu skaluje wynik do dlugosci 1.
% Macierz obrotu -> kwaternion [w x y z] (bez toolboxow).
    tr = trace(R);
    if tr > 0
        s = sqrt(tr+1)*2;
        w = 0.25*s; x = (R(3,2)-R(2,3))/s; y = (R(1,3)-R(3,1))/s; z = (R(2,1)-R(1,2))/s;
    elseif R(1,1) > R(2,2) && R(1,1) > R(3,3)
        s = sqrt(1+R(1,1)-R(2,2)-R(3,3))*2;
        w = (R(3,2)-R(2,3))/s; x = 0.25*s; y = (R(1,2)+R(2,1))/s; z = (R(1,3)+R(3,1))/s;
    elseif R(2,2) > R(3,3)
        s = sqrt(1+R(2,2)-R(1,1)-R(3,3))*2;
        w = (R(1,3)-R(3,1))/s; x = (R(1,2)+R(2,1))/s; y = 0.25*s; z = (R(2,3)+R(3,2))/s;
    else
        s = sqrt(1+R(3,3)-R(1,1)-R(2,2))*2;
        w = (R(2,1)-R(1,2))/s; x = (R(1,3)+R(3,1))/s; y = (R(2,3)+R(3,2))/s; z = 0.25*s;
    end
    q = [w x y z] / norm([w x y z]);
end

function ptsW = ptsToWorld(pts,pos,R,lm)
% PO CO: Przenosi punkty z pomiaru lidaru do wspolrzednych calego swiata.
% WEJSCIE: pts - punkty w ukladzie czujnika; pos - polozenie drona;
%          R - aktualny obrot drona; lm - wybrane podczas kalibracji mapowanie osi.
% WYJSCIE: ptsW - te same punkty zapisane jako [x y z] w ukladzie ENU.
% JAK: Najpierw poprawia kolejnosc i znaki osi czujnika, potem obraca punkty
%      zgodnie z przechylem drona i dodaje polozenie lidaru nad dronem.
% Surowe punkty lidaru -> uklad swiata ENU, z mapowaniem osi lm = [i1 i2 sx sy sz]:
% przod = sx*pts(:,i1), lewo = sy*pts(:,i2), gora = sz*pts(:,3); potem pelny obrot R drona.
    body = [lm(3)*pts(:,lm(1)), lm(4)*pts(:,lm(2)), lm(5)*pts(:,3)];
    org  = pos + (R*[0;0;0.2])';                 % lidar 0.2 m nad srodkiem drona
    ptsW = body*R' + org;
end

function pts = scanAt(scene,plat,lidar,isNED,pos,att,p)
% PO CO: Wykonuje pomiar lidaru w zadanym polozeniu i ustawieniu drona.
% WEJSCIE: scena, dron i lidar; isNED - uklad sceny; pos - pozycja ENU;
%          att - [roll pitch yaw]; p - parametry, w tym minimalny zasieg.
% WYJSCIE: pts - surowe punkty z lidaru w ukladzie czujnika.
% JAK: Ustawia drona, robi do szesciu prob odczytu, usuwa bledne punkty
%      oraz pomiary zbyt bliskie obudowie. Konczy po pierwszym poprawnym skanie.
% Ustawia drona w pozycji pos (ENU) z orientacja att = [roll pitch yaw]
% i zwraca surowe punkty lidaru (uklad czujnika). Wymaga setup(scene).
    R = rotZYX(att);  q = attitudeQuat(R,isNED);
    pts = zeros(0,3);
    for k = 1:6
        move(plat,[toScn(pos,isNED) 0 0 0 0 0 0 q 0 0 0]);
        advance(scene); updateSensors(scene);
        [isUpd,~,pc] = read(lidar);
        if isUpd && ~isempty(pc)
            P = reshape(pc.Location,[],3);
            P(any(~isfinite(P),2),:) = [];
            P(vecnorm(P,2,2) < p.minRng,:) = [];
            if ~isempty(P), pts = P; return; end
        end
    end
end

function e = pctErr(v)
% PO CO: Liczy 60. percentyl podanych bledow, zamiast zwyklej sredniej.
% WEJSCIE: v - lista wartosci bledu.
% WYJSCIE: e - wartosc, ktorej nie przekracza 60 procent probek.
% JAK: Sortuje liczby i wybiera element z pozycji odpowiadajacej 60 procentom.
%      Pojedyncze bardzo duze bledy maja przez to mniejszy wplyw na wynik.
% 60. percentyl bledu (odporny na punkty odstajace, np. echa na krawedziach).
    s = sort(v(:));
    e = s(max(1,ceil(0.6*numel(s))));
end

function [swapBest,lm,errBest,valErr] = calibrateFrames(p,flipMeshZ)
% PO CO: Automatycznie ustala, jak osie lidaru i sceny sa skierowane.
% WEJSCIE: p - parametry lidaru; flipMeshZ - opcjonalna korekta osi pionowej.
% WYJSCIE: swapBest - czy zamienic X z Y w meshu; lm - mapowanie osi lidaru;
%          errBest - blad najlepszego dopasowania; valErr - bledy testow orientacji.
% JAK: Buduje scene o znanych przeszkodach, sprawdza mozliwe kombinacje
%      znakow i kolejnosci osi, wybiera te z najmniejszym bledem, a potem
%      testuje ja ponownie przy roznych kierunkach i przechylach drona.
% Dobiera (a) kolejnosc XY w meshach (tylko NED) i (b) mapowanie osi czujnika
% (przod/lewo/gora wraz ze znakami) tak, by punkty lidaru lezaly na znanych
% przeszkodach i na podlozu. Potem waliduje m.in. przy przechylach drona.
    cs = calScenario();
    calPos = cs.calPos;
    maps = zeros(0,5);
    for ij = [1 2; 2 1]'
        for sx = [1 -1]
            for sy = [1 -1]
                for sz = [1 -1]
                    maps(end+1,:) = [ij' sx sy sz]; %#ok<AGROW>
                end
            end
        end
    end
    errBest = inf; swapBest = false; lm = maps(1,:);

    for swapXY = [false true]
        [scene,plat,lidar,isNED] = buildScene(p,cs,calPos,swapXY,flipMeshZ);
        if ~isNED && swapXY, break; end
        setup(scene);
        pts = scanAt(scene,plat,lidar,isNED,calPos,[0 0 0],p);
        if size(pts,1) < 5, continue; end
        for k = 1:size(maps,1)
            w = ptsToWorld(pts,calPos,eye(3),maps(k,:));
            e = pctErr(abs(truthClear(w,cs)));
            if e < errBest, errBest = e; swapBest = swapXY; lm = maps(k,:); end
        end
    end

    valErr = [inf inf inf];
    [scene,plat,lidar,isNED] = buildScene(p,cs,calPos,swapBest,flipMeshZ);
    setup(scene);
    atts = [0 0 pi/2; 0 0 pi/4; -0.2 0.25 0.5];      % [roll pitch yaw]
    for k = 1:3
        pts = scanAt(scene,plat,lidar,isNED,calPos,atts(k,:),p);
        if size(pts,1) >= 5
            w = ptsToWorld(pts,calPos,rotZYX(atts(k,:)),lm);
            valErr(k) = pctErr(abs(truthClear(w,cs)));
        end
    end
end

% ------------------------- PRAWDA TERENOWA (do oceny) ---------------------
function d = truthClear(P,scn)
% PO CO: Sprawdza, jak blisko punkt znajduje sie od prawdziwych przeszkod.
% WEJSCIE: P - punkty [x y z]; scn - prawdziwy opis walcow i prostopadloscianow.
% WYJSCIE: d - odleglosc od najblizszej przeszkody lub ziemi; wynik ujemny
%         oznacza, ze punkt znajduje sie wewnatrz przeszkody.
% JAK: Dla kazdego punktu liczy odleglosc od walcow i blokow, a potem wybiera
%      najmniejsza. Ta funkcja sluzy do oceny i wykrywania kolizji, nie do nawigacji.
% Odleglosc punktow P (Nx3) do najblizszej powierzchni przeszkody lub podloza
% (ujemna = wewnatrz przeszkody). Uzywane do kalibracji i wykrywania kolizji
% - NIE do sterowania.
    d = P(:,3);                                           % podloze z = 0
    for i = 1:size(scn.cyl,1)
        c  = scn.cyl(i,:);
        dr = hypot(P(:,1)-c(1),P(:,2)-c(2)) - c(3);
        dz = max(c(4)-P(:,3),P(:,3)-c(5));
        m  = max(dr,dz);
        dd = hypot(max(dr,0),max(dz,0));
        dd(m<0) = m(m<0);
        d = min(d,dd);
    end
    for i = 1:size(scn.box,1)
        b  = scn.box(i,:);
        qx = max(b(1)-P(:,1),P(:,1)-b(3));
        qy = max(b(2)-P(:,2),P(:,2)-b(4));
        qz = max(b(5)-P(:,3),P(:,3)-b(6));
        m  = max(max(qx,qy),qz);
        dd = sqrt(max(qx,0).^2 + max(qy,0).^2 + max(qz,0).^2);
        dd(m<0) = m(m<0);
        d = min(d,dd);
    end
end

% ------------------------- DYNAMIKA KWADROKOPTERA -------------------------
function [pos,vel,att,attRate,acc,Tm] = stepDynamics(pos,vel,att,attRate,vDes,yawDes,wind,p)
% PO CO: Oblicza, jak dron naprawde poruszy sie w jednym kroku symulacji.
% WEJSCIE: aktualne polozenie, predkosc, katy i ich zmiany; vDes/yawDes -
%          zadana predkosc i kurs; wind - wiatr; p - parametry fizyki i regulatora.
% WYJSCIE: zaktualizowane polozenie, predkosc, orientacja, tempo obrotu,
%          przyspieszenie oraz Tm - przyspieszenie pochodzace od ciagu.
% JAK: Regulator wylicza wymagane przyspieszenie, ogranicza je do mozliwego
%      przechylu i ciagu, powoli zmienia katy drona, a na koncu liczy ruch
%      z ciagu, grawitacji i oporu powietrza wzgledem wiatru.
% Kaskada: predkosc zadana -> przyspieszenie zadane -> przechyl/pochylenie zadane
% -> dynamika postawy 2. rzedu -> sila ciagu wzdluz REALNEJ osi drona.
% Przyspieszenie poziome jest mozliwe tylko przez przechyl (z opoznieniem),
% a ciag jest ograniczony (twr) i przechyl limitowany (maxTilt).
    nSub = round(p.dt/p.dtPhys);  dtp = p.dt/nSub;
    Tm = p.g;  acc = [0 0 0];
    for s = 1:nSub
        % regulator predkosci (z czesciowa kompensacja oporu)
        aCmd = p.kv*(vDes - vel) + p.dragEst*p.kDrag*vel;
        aCmd(3) = min(max(aCmd(3),-0.6*p.g),(p.twr-1)*p.g*0.9);
        azd   = aCmd(3) + p.g;                          % wymagane przysp. pionowe + kompensacja grawitacji
        ahMax = azd*tan(p.maxTilt);                     % limit przechylu
        ah = aCmd(1:2);  nh = norm(ah);
        if nh > ahMax, ah = ah/nh*ahMax; end
        ad = [ah azd];
        Tm = min(norm(ad),p.twr*p.g);                   % przyspieszenie od ciagu (ograniczone)
        b3 = ad/norm(ad);                               % zadany kierunek osi ciagu

        % zadany przechyl/pochylenie dla biezacego kursu
        psi  = att(3);
        phiD = asin(max(-1,min(1,b3(1)*sin(psi) - b3(2)*cos(psi))));
        thD  = atan2(b3(1)*cos(psi) + b3(2)*sin(psi),b3(3));

        % dynamika postawy (2. rzedu) i kursu (z limitem predkosci katowej)
        attAcc  = p.attWn^2*([phiD thD] - att(1:2)) - 2*p.attZeta*p.attWn*attRate;
        attRate = attRate + attAcc*dtp;
        att(1:2) = max(min(att(1:2) + attRate*dtp,1.2),-1.2);
        ey = atan2(sin(yawDes-psi),cos(yawDes-psi));
        att(3) = psi + max(min(p.yawK*ey,p.yawRateMax),-p.yawRateMax)*dtp;

        % translacja: ciag wzdluz rzeczywistej osi drona + grawitacja + opor wzgledem wiatru
        r = att(1); q = att(2); y = att(3);
        b3a = [cos(y)*sin(q)*cos(r) + sin(y)*sin(r), ...
               sin(y)*sin(q)*cos(r) - cos(y)*sin(r), ...
               cos(q)*cos(r)];
        acc = Tm*b3a - [0 0 p.g] - p.kDrag*(vel - wind);
        vel = vel + acc*dtp;
        pos = pos + vel*dtp;
    end
end

% ------------------------- MAPA WOKSELOWA 3D ------------------------------
function map = createMap(scn,p)
% PO CO: Zaklada pusta trojwymiarowa mape, do ktorej pozniej trafi lidar.
% WEJSCIE: scn - granice obszaru i wysokosc; p - rozmiar komorki oraz marginesy.
% WYJSCIE: map - struktura przechowujaca siatke, zajetosc i pola pomocnicze.
% JAK: Dzieli przestrzen na male kostki (woksele). Dodaje tez zapasowe komorki
%      na brzegach i przygotowuje dwie wersje przeszkod powiekszonych o margines.
% Siatka zajetosci 3D z paddingiem (granice zablokowane). blkA/blkB = zajetosc
% z inflacja o promien (droneR+margin) i mniejsza (zapasowa).
    g = p.gres;
    map.g = g;
    map.o = [scn.area(1) scn.area(3) p.zLo];
    map.n = [floor((scn.area(2)-scn.area(1))/g)+1, ...
             floor((scn.area(4)-scn.area(3))/g)+1, ...
             floor((scn.zMax-p.zLo)/g)+1];
    rA = max(2,ceil((p.droneR+p.margin)/g));  rB = max(1,rA-1);
    map.pad = rA + 1;
    map.N   = map.n + 2*map.pad;
    interior = false(map.N);
    interior(map.pad+(1:map.n(1)),map.pad+(1:map.n(2)),map.pad+(1:map.n(3))) = true;
    map.interior = interior;
    map.occ  = false(map.N);
    map.occ2 = false(map.n(1),map.n(2));
    map.blkA = ~interior;
    map.blkB = ~interior;
    map.off6 = [1 -1 map.N(1) -map.N(1) map.N(1)*map.N(2) -map.N(1)*map.N(2)];
    map.offA = ballOffsets(rA,map.N);
    map.offB = ballOffsets(rB,map.N);
end

function off = ballOffsets(r,N)
% PO CO: Wylicza, ktore komorki tworza mala kule wokol jednej komorki mapy.
% WEJSCIE: r - promien kuli w liczbie komorek; N - wymiary calej siatki.
% WYJSCIE: off - przesuniecia indeksow, ktore trzeba oznaczyc jako zajete.
% JAK: Sprawdza wszystkie komorki w pudelku od -r do +r i zostawia tylko
%      te, ktore leza wewnatrz kuli. Pozwala to powiekszac przeszkody o margines.
    % Tworzymy wszystkie przesuniecia w pudelku i zostawiamy te w kuli.
    [a,b,c] = ndgrid(-r:r);
    m = a.^2 + b.^2 + c.^2 <= r^2 + 0.5;
    % Zamieniamy przesuniecia 3D na przesuniecia w liniowym indeksie MATLAB-a.
    off = (a(m) + b(m)*N(1) + c(m)*N(1)*N(2))';
end

function map = mapClear(map)
% PO CO: Usuwa dotychczasowe pomiary przeszkod z mapy.
% WEJSCIE/WYJSCIE: map - ta sama mapa, ale bez zapamietanych ech lidaru.
% JAK: Zeruje zajetosc i odtwarza blokade brzegow. Uzywane, gdy planer kilka
%      razy z rzedu nie znajduje drogi i trzeba zebrac pomiary od nowa.
    % Zerujemy komorki z pomiarami lidaru.
    map.occ(:)  = false;
    map.occ2(:) = false;
    % Zewnetrzny padding nadal jest zablokowany - dron nie moze wyjsc poza mape.
    map.blkA = ~map.interior;
    map.blkB = ~map.interior;
end

function idx = worldToIdx(map,P)
% PO CO: Zamienia prawdziwe wspolrzedne [x y z] na indeksy komorek mapy.
% WEJSCIE: map - opis siatki; P - jeden punkt albo wiele punktow w wierszach.
% WYJSCIE: idx - indeksy liniowe MATLAB-a wskazujace odpowiednie woksele.
% JAK: Dzieli polozenie przez rozmiar komorki, dodaje poczatek mapy i padding,
%      a na koncu przycina wynik, zeby indeks nigdy nie wyszedl poza mape.
% Wspolrzedne swiata -> indeks liniowy w siatce z paddingiem (z przycieciem do zakresu).
    ij = round((P - map.o)/map.g) + 1 + map.pad;
    ij(:,1) = min(max(ij(:,1),1),map.N(1));
    ij(:,2) = min(max(ij(:,2),1),map.N(2));
    ij(:,3) = min(max(ij(:,3),1),map.N(3));
    idx = sub2ind(map.N,ij(:,1),ij(:,2),ij(:,3));
end

function [map,newXY] = mapUpdate(map,P)
% PO CO: Wpisuje nowe odbicia lidaru do mapy zajetosci 3D.
% WEJSCIE: map - dotychczasowa mapa; P - punkty lidaru w ukladzie swiata.
% WYJSCIE: map - mapa uzupelniona o przeszkody; newXY - nowe polozenia XY
%         do narysowania na pomocniczym widoku 2D.
% JAK: Odrzuca punkty poza obszarem, znajduje ich komorki i oznacza je jako
%      zajete. Nastepnie powieksza przeszkody o bezpieczny margines dla drona.
% Dodaje echa lidaru (swiat, Nx3) do mapy zajetosci i aktualizuje inflacje.
% newXY = polozenia XY nowo zajetych komorek (do rysowania mapy 2D).
    newXY = zeros(0,2);
    if isempty(P), return; end
    i = round((P(:,1)-map.o(1))/map.g) + 1;
    j = round((P(:,2)-map.o(2))/map.g) + 1;
    k = round((P(:,3)-map.o(3))/map.g) + 1;
    ok = i>=1 & i<=map.n(1) & j>=1 & j<=map.n(2) & k>=1 & k<=map.n(3);
    if ~any(ok), return; end
    i = i(ok); j = j(ok); k = k(ok);

    % Osobna mapa XY sluzy tylko do pokazania wykrytych przeszkod na wykresie 2D.
    lin2 = sub2ind(map.n(1:2),i,j);
    new2 = unique(lin2(~map.occ2(lin2)));
    if ~isempty(new2)
        map.occ2(new2) = true;
        [a,b] = ind2sub(map.n(1:2),new2);
        newXY = [map.o(1) + (a-1)*map.g, map.o(2) + (b-1)*map.g];
    end

    idx = sub2ind(map.N,i+map.pad,j+map.pad,k+map.pad);
    idx = unique(idx(~map.occ(idx)));
    if isempty(idx), return; end
    map.occ(idx) = true;
    map.blkA(idx + map.offA) = true;
    map.blkB(idx + map.offB) = true;
end

% ------------------------- PLANER 3D --------------------------------------
function [wp,ok] = planPath3D(map,pos,goal,relax)
% PO CO: Wybiera trase 3D od aktualnego polozenia drona do celu.
% WEJSCIE: map - mapa przeszkod; pos - polozenie drona; goal - cel;
%          relax - czy planer ma najpierw sprobowac mniejszego marginesu.
% WYJSCIE: wp - lista punktow trasy; ok - true, gdy trase udalo sie znalezc.
% JAK: Probuje znalezc droge najpierw z wiekszym zapasem od przeszkod.
%      Jesli to sie nie uda, probuje ponownie z mniejszym zapasem.
% Planuje sciezke 3D w mapie. Najpierw z pelna inflacja (blkA), a gdy sie nie
% da - z mniejsza (blkB). Przy relax = true kolejnosc jest odwrocona.
    wp = []; ok = false;
    if relax, order = [2 1]; else, order = [1 2]; end
    for v = order
        if v == 1, blk = map.blkA; else, blk = map.blkB; end
        [wp,ok] = bfsPlan(map,blk,pos,goal);
        if ok, return; end
    end
end

function [wp,ok] = bfsPlan(map,blk,pos,goal)
% PO CO: Szuka drogi przez wolne komorki mapy, od startu do celu.
% WEJSCIE: map - geometria siatki; blk - komorki zablokowane; pos/goal - konce trasy.
% WYJSCIE: wp - uproszczona lista punktow drogi; ok - czy droga istnieje.
% JAK: Rozlewa od celu fale BFS, czyli zapisuje odleglosc kazdej komorki
%      od celu. Potem idzie od drona do komorek coraz blizszych celu i usuwa
%      zbedne zakrety, laczac punkty najdluzszymi bezpiecznymi odcinkami.
% Fala BFS (6-sasiedztwo) od celu do drona w siatce 3D, potem zejscie po
% gradiencie i wygladzanie ("string pulling") z testem widocznosci.
    wp = []; ok = false;
    sIdx = worldToIdx(map,pos);
    gIdx = worldToIdx(map,goal);
    % wokol drona i celu zakladamy wolna przestrzen (inflacja moglaby je zablokowac)
    clr = sIdx + map.offA;  clr = clr(map.interior(clr));  blk(clr) = false;
    clr = gIdx + map.offA;  clr = clr(map.interior(clr));  blk(clr) = false;
    if blk(sIdx) || blk(gIdx), return; end

    dist = zeros(map.N,"int16");
    mark = zeros(numel(blk),1,"int32");
    % vis pamieta, ktore komorki zostaly juz odwiedzone przez algorytm BFS.
    vis  = blk;
    vis(gIdx) = true;  dist(gIdx) = 1;
    front = gIdx;  d = 1;
    while ~isempty(front) && dist(sIdx) == 0
        nb = front + map.off6;                 % (n x 1) + (1 x 6)
        nb = nb(:);
        nb = nb(~vis(nb));
        if isempty(nb), break; end
        ids = int32((1:numel(nb))');
        mark(nb) = ids;                        % usuwanie duplikatow bez sortowania
        nb = nb(mark(nb) == ids);
        vis(nb) = true;
        d = d + 1;
        dist(nb) = int16(d);
        front = nb;
    end
    if dist(sIdx) == 0, return; end

    % zejscie od drona do celu po malejacej odleglosci (preferuj blizej celu)
    [gx,gy,gz] = ind2sub(map.N,gIdx);
    cur = sIdx;  cells = cur;
    while dist(cur) > 1
        nb = cur + map.off6;
        cand = nb(dist(nb) == dist(cur)-1);
        if numel(cand) > 1
            [cx,cy,cz] = ind2sub(map.N,cand);
            [~,kk] = min((cx-gx).^2 + (cy-gy).^2 + (cz-gz).^2);
            cand = cand(kk);
        end
        cur = cand;
        cells(end+1,1) = cur; %#ok<AGROW>
    end
    [ix,iy,iz] = ind2sub(map.N,cells);
    W = map.o + ([ix iy iz] - map.pad - 1)*map.g;

    M = size(W,1);
    if M > 2, W = W(unique([1:4:M M]),:); end
    W(1,:) = pos;  W(end,:) = goal;

    % wygladzanie: z kazdego punktu skacz do najdalszego widocznego
    % Zaczynamy od pierwszego punktu i probujemy polaczyc go od razu z celem.
    out = W(1,:);  i = 1;  Mw = size(W,1);
    while i < Mw
        j = Mw;
        while j > i+1 && ~losFree(map,blk,W(i,:),W(j,:))
            j = j - 1;
        end
        out(end+1,:) = W(j,:); %#ok<AGROW>
        i = j;
    end
    wp = out;  ok = true;
end

function free = losFree(map,blk,a,b)
% PO CO: Sprawdza, czy mozna poleciec prosto z punktu a do punktu b.
% WEJSCIE: map - siatka; blk - maska zajetych komorek; a/b - konce odcinka.
% WYJSCIE: free - true, jesli odcinek nie przecina zadnej zablokowanej komorki.
% JAK: Ustawia wiele probek wzdluz odcinka i sprawdza, czy kazda lezy w wolnym
%      wokselu. Im dluzszy odcinek, tym wiecej punktow jest sprawdzanych.
% Czy odcinek a-b przechodzi tylko przez wolne komorki?
    L = norm(b-a);
    n = max(2,ceil(L/(0.5*map.g)));
    tt = linspace(0,1,n)';
    P = a + tt.*(b-a);
    free = ~any(blk(worldToIdx(map,P)));
end

function b = pathBlocked(map,wp,pos)
% PO CO: Wykrywa, czy zaplanowana droga zostala zablokowana przez nowe echo lidaru.
% WEJSCIE: map - aktualna mapa; wp - punkty trasy; pos - pozycja drona.
% WYJSCIE: b - true, gdy bliska czesc drogi przechodzi przez zajeta komorke.
% JAK: Sprawdza fragment trasy do 15 m przed dronem. Pomija maly obszar
%      bezposrednio przy dronie, zeby nie reagowac na jego wlasne polozenie.
% Czy sciezka na najblizszych 15 m (pomijajac 1.2 m tuz przy dronie) przechodzi
% przez komorke zajeta wg zapasowej (mniejszej) inflacji?
    b = false;
    if size(wp,1) < 2, return; end
    [Q,s] = pathNearest(wp,pos);
    pts = [Q; wp(s+1:end,:)];
    seg = vecnorm(diff(pts),2,2);
    cum = [0; cumsum(seg)];
    sPts = zeros(0,3);
    for k = 1:numel(seg)
        if cum(k) > 15, break; end
        n  = max(2,ceil(seg(k)/(0.5*map.g)));
        tt = linspace(0,1,n)';
        sPts = [sPts; pts(k,:) + tt.*(pts(k+1,:)-pts(k,:))]; %#ok<AGROW>
    end
    if isempty(sPts), return; end
    sPts(vecnorm(sPts-pos,2,2) < 1.2,:) = [];
    if isempty(sPts), return; end
    b = any(map.blkB(worldToIdx(map,sPts)));
end

function [Q,s] = pathNearest(wp,pos)
% PO CO: Znajduje najblizsze miejsce na aktualnej trasie.
% WEJSCIE: wp - punkty trasy; pos - polozenie drona.
% WYJSCIE: Q - najblizszy punkt na trasie; s - numer odcinka, na ktorym lezy Q.
% JAK: Dla kilku pierwszych odcinkow rzutuje pozycje drona na kazdy odcinek,
%      wybiera rzut o najmniejszej odleglosci i zwraca go.
% Najblizszy punkt Q na poczatkowych odcinkach sciezki i indeks odcinka s.
    n = size(wp,1);
    if n < 2, Q = wp(1,:); s = 1; return; end
    m  = min(n-1,4);
    A  = wp(1:m,:);  B = wp(2:m+1,:);  AB = B - A;
    tt = min(1,max(0,sum((pos-A).*AB,2) ./ max(sum(AB.^2,2),1e-9)));
    Qs = A + tt.*AB;
    [~,s] = min(vecnorm(Qs-pos,2,2));
    Q = Qs(s,:);
end

function [tgt,remain,tc] = pathCarrot(wp,pos,Ld)
% PO CO: Wybiera punkt, do ktorego dron powinien teraz kierowac.
% WEJSCIE: wp - trasa; pos - aktualna pozycja; Ld - odleglosc punktu przed dronem.
% WYJSCIE: tgt - punkt docelowy na trasie; remain - dlugosc pozostalej drogi;
%          tc - miara ostrosci zakretu (mniejsza wartosc oznacza mocniejszy zakret).
% JAK: Zaczyna od najblizszego miejsca trasy i przesuwa sie wzdluz niej o Ld.
%      Dodatkowo ocenia kierunek kolejnych odcinkow, aby mozna bylo zwolnic
%      przed zakretem.
% Punkt na sciezce w odleglosci Ld przed dronem ("marchewka"), dlugosc sciezki
% do celu oraz cos kata zakretu sciezki w zasiegu marchewki (do zwalniania).
    n = size(wp,1);  tc = 1;
    if n < 2
        tgt = wp(1,:);  remain = norm(tgt-pos);  return;
    end
    [Q,s] = pathNearest(wp,pos);
    pts = [Q; wp(s+1:end,:)];
    seg = vecnorm(diff(pts),2,2);
    remain = sum(seg);
    cum = [0; cumsum(seg)];
    if Ld >= remain
        tgt = pts(end,:);
        k = numel(seg);
    else
        k = find(cum > Ld,1) - 1;
        tgt = pts(k,:) + (pts(k+1,:)-pts(k,:))*(Ld-cum(k))/max(seg(k),1e-9);
    end
    d1 = (pts(2,:)-pts(1,:)) / max(seg(1),1e-9);
    dk = (pts(k+1,:)-pts(k,:)) / max(seg(k),1e-9);
    k2 = min(k+1,numel(seg));
    dn = (pts(k2+1,:)-pts(k2,:)) / max(seg(k2),1e-9);
    tc = min(dot(d1,dk),dot(d1,dn));
end

function [vRep,dNear,dFront] = repulsion3D(pos,P,p,vDir)
% PO CO: Odsuwa drona od przeszkod wykrytych w ostatnim skanie lidaru.
% WEJSCIE: pos - pozycja drona; P - punkty lidaru; p - zasiegi i sila odpychania;
%          vDir - kierunek, w ktorym dron chce leciec.
% WYJSCIE: vRep - dodatkowa predkosc odsuwajaca od przeszkod; dNear -
%          odleglosc do najblizszego echa; dFront - odleglosc przed dronem.
% JAK: Dzieli przestrzen wokol drona na sektory, bierze najblizsze echo
%      w kazdym sektorze i sumuje wektory odsuwajace od tych ech.
% Lokalne odpychanie 3D od biezacych ech lidaru (sektory az x el, najblizsze
% echo w sektorze, sumowanie wektorowe) + odleglosc do przeszkody na wprost.
    vRep = [0 0 0];  dNear = inf;  dFront = inf;
    if isempty(P), return; end
    % d to wektory od drona do ech, a r to dlugosci tych wektorow.
    d = P - pos;  r = vecnorm(d,2,2);
    dNear = min(r);
    nv = norm(vDir);
    if nv > 0.1
        cs = (d*(vDir/nv)') ./ max(r,1e-6);
        mF = cs > cosd(30);
        if any(mF), dFront = min(r(mF)); end
    end
    m = r < p.dRep;
    if ~any(m), return; end
    d = d(m,:);  r = r(m);
    nA = 18;  nE = 6;
    az = atan2(d(:,2),d(:,1));
    el = asin(max(-1,min(1,d(:,3)./r)));
    ia = min(nA,floor((az+pi)/(2*pi)*nA)+1);
    ie = min(nE,floor((el+pi/2)/pi*nE)+1);
    bin  = ia + (ie-1)*nA;
    dBin = accumarray(bin,r,[nA*nE 1],@min,inf);
    bi = find(isfinite(dBin));
    ia = mod(bi-1,nA)+1;  ie = floor((bi-1)/nA)+1;
    aC = -pi + (ia-0.5)*2*pi/nA;
    eC = -pi/2 + (ie-0.5)*pi/nE;
    u  = [cos(eC).*cos(aC) cos(eC).*sin(aC) sin(eC)];
    di = dBin(bi);
    w  = 1./max(di-p.dSafe,0.05) - 1/(p.dRep-p.dSafe);
    vRep = -p.kRep * sum(u.*w,1);
    n = norm(vRep);
    if n > p.vMax, vRep = vRep/n*p.vMax; end
end

% ------------------------- WIZUALIZACJA 3D --------------------------------
function drawScene3D(ax,scn,startPos,goalPos)
% PO CO: Rysuje statyczny widok 3D calego scenariusza.
% WEJSCIE: ax - os wykresu; scn - przeszkody i granice; startPos/goalPos - start i cel.
% WYJSCIE: Brak - funkcja dodaje obiekty bezposrednio do podanego wykresu.
% JAK: Rysuje podloze, walce, bloki, punkt startu i cel. Nie porusza dronem;
%      odswiezanie jego modelu wykonuje osobna funkcja setCrazyfliePose.
% Rysuje podloze i przeszkody scenariusza w 3D (uklad ENU).
    hold(ax,"on");
    a = scn.area;  H = scn.obsH;
    patch(ax,[a(1) a(2) a(2) a(1)],[a(3) a(3) a(4) a(4)],zeros(1,4),[0.45 0.65 0.45],"EdgeColor","none");
    th = linspace(0,2*pi,40);
    for i = 1:size(scn.cyl,1)
        c = scn.cyl(i,:);  cx = c(1); cy = c(2); r = c(3); z0 = c(4); z1 = c(5);
        [X,Y,Z] = cylinder(r,40);
        surf(ax,X+cx,Y+cy,Z*(z1-z0)+z0,"FaceColor",[0.65 0.35 0.25],"EdgeColor","none");
        patch(ax,cx+r*cos(th),cy+r*sin(th),z1*ones(size(th)),[0.65 0.35 0.25],"EdgeColor","none");
    end
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    for i = 1:size(scn.box,1)
        b = scn.box(i,:);
        V = [b(1) b(2) b(5); b(3) b(2) b(5); b(3) b(4) b(5); b(1) b(4) b(5); ...
             b(1) b(2) b(6); b(3) b(2) b(6); b(3) b(4) b(6); b(1) b(4) b(6)];
        col = ternary(b(5) > 0.1,[0.45 0.55 0.8],[0.55 0.55 0.62]);
        patch(ax,"Faces",F,"Vertices",V,"FaceColor",col,"FaceAlpha",0.92, ...
            "EdgeColor",[0.3 0.3 0.35],"FaceLighting","flat");
    end
    plot3(ax,startPos(1),startPos(2),0.05,"gs","MarkerSize",10,"MarkerFaceColor","g");
    plot3(ax,[goalPos(1) goalPos(1)],[goalPos(2) goalPos(2)],[0 goalPos(3)],"r-","LineWidth",1.5);
    plot3(ax,goalPos(1),goalPos(2),goalPos(3),"rp","MarkerSize",14,"MarkerFaceColor","r");
    axis(ax,"equal");
    axis(ax,[a(1) a(2) a(3) a(4) 0 H+2]);
    grid(ax,"on"); box(ax,"on");
    xlabel(ax,"x [m]"); ylabel(ax,"y [m]"); zlabel(ax,"z [m]");
    ax.Projection = "perspective";
    light(ax,"Position",[-1 -1 2],"Style","infinite");
    view(ax,-40,35);
end

function cf = createCrazyflie(ax,viz)
% PO CO: Tworzy model drona Crazyflie do wyswietlania w oknie 3D.
% WEJSCIE: ax - wykres, na ktorym ma byc dron; viz - ustawienia modelu i pliku STL.
% WYJSCIE: cf - uchwyty do glownego modelu i czterech smigiel.
% JAK: Jesli podano poprawny plik STL, wczytuje go. W przeciwnym razie
%      sklada uproszczony model z korpusu, ramion, silnikow i smigiel.
% Model Crazyflie 2.x (proceduralny, w metrach, srodek w (0,0,0), przod = +x):
% plytka, 4 ramiona na przekatnych (92 mm miedzy silnikami), silniki, akumulator,
% smigla 45 mm (obracane w setCrazyfliePose). Opcjonalnie wczytuje plik STL.
    cf.tf = hgtransform("Parent",ax);
    cf.prop = gobjects(0);  cf.spinDir = [1 -1 1 -1];
    if strlength(viz.stlFile) > 0 && isfile(viz.stlFile)
        tr = stlread(viz.stlFile);
        patch("Parent",cf.tf,"Faces",tr.ConnectivityList,"Vertices",tr.Points*viz.stlUnit, ...
            "FaceColor",[0.2 0.2 0.25],"EdgeColor","none","FaceLighting","gouraud", ...
            "BackFaceLighting","lit");
        return;
    end
    dark  = [0.12 0.12 0.14];  metal = [0.75 0.75 0.78];
    L = 0.0325;
    motorXY = [ L  L; -L  L; -L -L;  L -L];
    addBox(cf.tf,[0 0 0],[0.036 0.030 0.003],dark);
    addBox(cf.tf,[0 0 -0.006],[0.022 0.012 0.007],[0.25 0.35 0.7]);
    addBox(cf.tf,[0.014 0 0.003],[0.008 0.006 0.003],[1 0.45 0.1]);
    th  = linspace(0,2*pi,20);
    bx  = 0.0115*(1+cos(th));  by = 0.0034*sin(th);
    thd = linspace(0,2*pi,30);
    for k = 1:4
        ang = atan2(motorXY(k,2),motorXY(k,1));  armLen = norm(motorXY(k,:));
        h = hgtransform("Parent",cf.tf,"Matrix",makehgtform("zrotate",ang));
        addBox(h,[armLen/2 0 0],[armLen 0.007 0.0025],dark);
        hm = hgtransform("Parent",cf.tf,"Matrix",makehgtform("translate",[motorXY(k,:) 0]));
        [X,Y,Z] = cylinder(0.0036,14);
        surface("Parent",hm,"XData",X,"YData",Y,"ZData",Z*0.016-0.008, ...
            "FaceColor",metal,"EdgeColor","none");
        hs = hgtransform("Parent",hm);
        pc = ternary(mod(k,2)==1,[0.92 0.92 0.95],[0.25 0.25 0.3]);
        for sg = [1 -1]
            patch("Parent",hs,"XData",sg*bx,"YData",sg*by,"ZData",0.010*ones(size(bx)), ...
                "FaceColor",pc,"EdgeColor","none","BackFaceLighting","lit");
        end
        patch("Parent",hs,"XData",0.0225*cos(thd),"YData",0.0225*sin(thd), ...
            "ZData",0.0102*ones(size(thd)),"FaceColor",[0.7 0.85 1],"FaceAlpha",0.12, ...
            "EdgeColor",[0.5 0.6 0.8],"EdgeAlpha",0.3);
        cf.prop(k) = hs;
    end
end

function addBox(parent,c,sz,col)
% PO CO: Dodaje do wykresu prosty pudelkowy element 3D.
% WEJSCIE: parent - obiekt nadrzedny; c - srodek pudelka; sz - jego wymiary;
%          col - kolor powierzchni.
% WYJSCIE: Brak - obiekt patch zostaje dodany do parent.
% JAK: Tworzy osiem naroznikow i szesc scian, a nastepnie rysuje je jako bryle.
% Prostopadloscian o srodku c i wymiarach sz jako obiekt patch.
    V0 = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
    F  = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch("Parent",parent,"Vertices",c + V0.*sz/2,"Faces",F,"FaceColor",col, ...
        "EdgeColor","none","FaceLighting","flat","BackFaceLighting","lit");
end

function setCrazyfliePose(cf,pos,yaw,pitch,roll,scale,spinAng)
% PO CO: Przesuwa i obraca model Crazyflie oraz kreci jego smiglami.
% WEJSCIE: cf - model z createCrazyflie; pos - polozenie; yaw/pitch/roll - katy;
%          scale - powiekszenie; spinAng - aktualny kat obrotu smigiel.
% WYJSCIE: Brak - funkcja zmienia macierze obiektow graficznych.
% JAK: Ustawia przesuniecie, trzy obroty i skale calego drona. Potem osobno
%      obraca kazde smiglo zgodnie z jego kierunkiem wirowania.
% Ustawia pozycje/orientacje modelu (ENU) i obraca smigla. Kolejnosc obrotow
% (kurs, pochylenie, przechyl) jest taka sama jak w dynamice (R = Rz*Ry*Rx).
    cf.tf.Matrix = makehgtform("translate",pos) * makehgtform("zrotate",yaw) * ...
        makehgtform("yrotate",pitch) * makehgtform("xrotate",roll) * makehgtform("scale",scale);
    for k = 1:numel(cf.prop)
        cf.prop(k).Matrix = makehgtform("zrotate",cf.spinDir(k)*spinAng);
    end
end

function updateCamera(ax,fig,pos,yaw,viz)
% PO CO: Ustawia polozenie kamery podczas lotu.
% WEJSCIE: ax - wykres 3D; fig - okno z wybranym trybem kamery; pos/yaw -
%          pozycja i kierunek drona; viz - odleglosc i wysokosc kamery.
% WYJSCIE: Brak - zmienia ustawienia kamery wykresu.
% JAK: W trybie follow kamera lagodnie podaza za dronem. W trybie overview
%      pokazuje caly obszar. Ostatni kierunek kamery jest pamietany miedzy wywolaniami.
% Kamera: "follow" - za dronem (z wygladzonym kursem), "overview" - caly obszar.
    persistent lastMode camYaw
    if isempty(camYaw), camYaw = yaw; end
    mode = fig.UserData.camMode;
    if mode == "follow"
        dy = atan2(sin(yaw-camYaw),cos(yaw-camYaw));
        camYaw = camYaw + 0.1*dy;
        ax.CameraUpVector   = [0 0 1];
        ax.CameraTarget     = pos;
        ax.CameraPosition   = pos + [-viz.camDist*cos(camYaw) -viz.camDist*sin(camYaw) viz.camHeight];
        ax.CameraViewAngle  = 50;
    elseif isempty(lastMode) || ~strcmp(lastMode,"overview")
        ax.CameraPositionMode = "auto"; ax.CameraTargetMode = "auto"; ax.CameraViewAngleMode = "auto";
        view(ax,-40,35);
    end
    lastMode = mode;
end

function camKeyPress(src,evt)
% PO CO: Reaguje na nacisniecie klawisza C i zmienia tryb kamery.
% WEJSCIE: src - okno, w ktorym nacisnieto klawisz; evt - informacja o klawiszu.
% WYJSCIE: Brak - zmienia pole camMode zapisane w danych okna.
% JAK: Po nacisnieciu C przelacza miedzy kamera za dronem i widokiem calej sceny.
% Klawisz C przelacza kamere 3D: za dronem <-> caly obszar.
    if strcmpi(evt.Key,"c")
        if src.UserData.camMode == "follow"
            src.UserData.camMode = "overview";
        else
            src.UserData.camMode = "follow";
        end
    end
end

function out = toScn(v,isNED)
% PO CO: Przelicza wspolrzedne miedzy ENU a NED.
% WEJSCIE: v - wektor lub wiersze wspolrzednych; isNED - czy scena uzywa NED.
% WYJSCIE: out - wspolrzedne w formacie wymaganym przez scene.
% JAK: Dla ENU nic nie zmienia. Dla NED zamienia os X z Y i odwraca znak Z.
% ENU <-> NED (ta sama operacja w obie strony). Dla ENU bez zmian.
    if isNED
        out = [v(:,2) v(:,1) -v(:,3)];
    else
        out = v;
    end
end

function out = ternary(c,a,b)
% PO CO: Zwraca jedna z dwoch wartosci zaleznie od warunku.
% WEJSCIE: c - warunek logiczny; a - wartosc dla true; b - wartosc dla false.
% WYJSCIE: out - wybrana wartosc.
% JAK: Dziala jak prosty zapis: jezeli c jest prawda, zwroc a, w przeciwnym
%      razie zwroc b. Jest to mala funkcja pomocnicza dla czytelnosci kodu.
    if c, out = a; else, out = b; end
end