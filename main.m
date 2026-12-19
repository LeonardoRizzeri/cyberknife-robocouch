clc
clear all
close all

%% Importazione dati robot
Cyber = load("Cyber.mat");
Couch = load("Couch.mat");

%% Estrazione dei parametri del Cyberknife - parametri DH ai [mm]
paramsCyber.a0=Cyber.dati.ai(1);
paramsCyber.a1=Cyber.dati.ai(2);
paramsCyber.a2=Cyber.dati.ai(3);
paramsCyber.a3=Cyber.dati.ai(4);
paramsCyber.a4=Cyber.dati.ai(5);
paramsCyber.a5=Cyber.dati.ai(6);

% parametri DH di [mm]
paramsCyber.d1=Cyber.dati.di(1);
paramsCyber.d2=Cyber.dati.di(2);
paramsCyber.d3=Cyber.dati.di(3);
paramsCyber.d4=Cyber.dati.di(4);
paramsCyber.d5=Cyber.dati.di(5);
paramsCyber.d6=Cyber.dati.di(6);

% parametri DH alphai [gradi]
paramsCyber.alpha0=Cyber.dati.alphai(1);
paramsCyber.alpha1=Cyber.dati.alphai(2);
paramsCyber.alpha2=Cyber.dati.alphai(3);
paramsCyber.alpha3=Cyber.dati.alphai(4);
paramsCyber.alpha4=Cyber.dati.alphai(5);
paramsCyber.alpha5=Cyber.dati.alphai(6);

%% Estrazione dei dati del robot RoboCouch - parametri DH ai [mm]
paramsCouch.a0=Couch.dati.ai(1);
paramsCouch.a1=Couch.dati.ai(2);
paramsCouch.a2=Couch.dati.ai(3);
paramsCouch.a3=Couch.dati.ai(4);
paramsCouch.a4=Couch.dati.ai(5);
paramsCouch.a5=Couch.dati.ai(6);

% parametri DH di [mm]
paramsCouch.d1=Couch.dati.di(1);
paramsCouch.d2=Couch.dati.di(2);
paramsCouch.d3=Couch.dati.di(3);
paramsCouch.d4=Couch.dati.di(4);
paramsCouch.d5=Couch.dati.di(5);
paramsCouch.d6=Couch.dati.di(6);

% parametri DH alphai [gradi]
paramsCouch.alpha0=Couch.dati.alphai(1);
paramsCouch.alpha1=Couch.dati.alphai(2);
paramsCouch.alpha2=Couch.dati.alphai(3);
paramsCouch.alpha3=Couch.dati.alphai(4);
paramsCouch.alpha4=Couch.dati.alphai(5);
paramsCouch.alpha5=Couch.dati.alphai(6);

% Posizione utensile rispetto alla flangia
paramsCyber.Ttn = Cyber.dati.Ttn;

% Posizione basi robot rispetto a world (disegno)
% si assume il RoboCouch come riferimento, mentre il Cyberknife è posizionato a 6500 mm 
%lungo l'asse x del sistema world
paramsCouch.T0w = eye(4);
paramsCyber.T0w = transP(6500,0,0);


%% Configurazioni iniziale e finale del RoboCouch
% pianificazione del movimento nello spazio dei giunti
q_couch_ini = [0,0,0,0,90,90];
q_couch_fin = [100,0,90,-90,90,90];
T = 2;                 %[s] durata del movimento
dt = 1/30;             %[s] step della simulazione
t = 0:dt:T;
N = length(t);

% Legge adimensionale normalizzata sigma
tau = t/T; % tau varia tra 0 e 1 nell'intervallo temporale considerato
sigma = 3*tau.^2 - 2*tau.^3;

% Traiettoria dei giunti
Q_couch = q_couch_ini(:)+ (q_couch_fin(:)-q_couch_ini(:))*sigma;

%% Target e terna utensile Cyber
m_couch = fwdkinCouch(q_couch_fin,paramsCouch);

% Target nel sistema del lettino
 Ptarget6 = [0; 1600; 100; 1];
 Ptargetw = m_couch.T6w * Ptarget6;

% Definizione di direzione e distanza del fascio
 azimut = 0;           %[°]
elevazione = 45;      %[°]
distanza = 800;       %[mm]

% Terna utensile rispetto al lettino
Torient = transZ(azimut) * transY(-90-elevazione);
Tt6_des = transP(Ptarget6(1),Ptarget6(2),Ptarget6(3)) * Torient * transP(0,0,-distanza);

% Terna utensile finale e punto di via
Ttw_des = m_couch.T6w * Tt6_des; % posa finale dell'utensile desiderata
Ttw_via = Ttw_des * transP(0,0,-200); % punto di passaggio intermedio 

angoloIniziale = 30; %[°]

% Terna utensile iniziale
Ttw_ini = Ttw_des * transP(1000,0,-200) * transY(angoloIniziale);

%% Cinematica inversa Cyber

% Configurazione cinematica del robot
conf.righty = 0;
conf.below = 0;
conf.flip = 1;
% i parametri definiti sopra consentono di selezionare una specifica soluzione tra le possibili configurazioni

% Punto robot finale
q_des = invkinCyber(Ttw_des,paramsCyber,conf);

% Punto robot iniziale
q_cyber_ini = invkinCyber(Ttw_ini,paramsCyber,conf);
m_cyber = fwdkinCyber(q_cyber_ini,paramsCyber);





%% Disegno

L = 80; %[mm]

% Creazione figura e impostazione dei parametri di visualizzazione
hf = figure(1);
clf
% Inizializzazione video

 video = VideoWriter('Video_Robocouch_CyberKnife','MPEG-4');
 video.FrameRate = 30; %[fps]
 video.Quality = 100; %[%]
 
 video.open;

hf.Name = 'NOTAZIONE DH CyberKnife e RoboCouch';
hf.NumberTitle = 'off';
hf.Color = 'w';

% Assi
axis equal
view(30,20)
grid on
rotate3d on
scala=10000;
xlabel 'x[mm]'
ylabel 'y[mm]'
zlabel 'z[mm]'
xlim(scala*[-0.2 0.9])
ylim(scala*[-0.35 0.2])
zlim(scala*[-0.1 0.3])

%% Simulazione temporale del movimento del RoboCouch
% Ad ogni istante viene selezionata la configurazione articolare corrispondente e viene calcolata la 
% cinematica diretta del lettino 
for i = 1:N


    % punto robot e cinematica diretta
    q_couch = Q_couch(:,i);
    m_couch = fwdkinCouch(q_couch,paramsCouch);


    % target nel sistema world 
    Ptargetw = m_couch.T6w * Ptarget6; % in funzione della configurazione corrente del RoboCouch

    
    % azzeramento disegno
    cla
    hold on


% Linee modello

line(m_cyber.Pw(1,:),m_cyber.Pw(2,:),m_cyber.Pw(3,:), ...
    'linestyle','--','color','b','linewidth',1)

line(m_couch.Pw(1,:),m_couch.Pw(2,:),m_couch.Pw(3,:), ...
    'linestyle','--','color','r','linewidth',1)
% segmento utensile-target
%line([Ttw_des(1,4),Ptargetw(1)],[Ttw_des(2,4),Ptargetw(2)], [Ttw_des(3,4),Ptargetw(3)],  'Color','m','LineWidth',2);

%% Terne di riferimento Cyber
% vengono rappresentate la terna world, la base robot, le terne associate ai giunti e la terna utensile:

disframe(eye(4),2*L,'o')          % disegno
disframe(paramsCyber.T0w,L,'s')  % base robot
disframe(m_cyber.T1w,L)
disframe(m_cyber.T2w,L)
disframe(m_cyber.T3w,L)
disframe(m_cyber.T4w,L)
disframe(m_cyber.T5w,L)
disframe(m_cyber.T6w,L)
Raggio(m_cyber.Ttw,50*L,'.')       % utensile

disframe(m_cyber.Ttw,150,'*');

%% Terne di riferimento Couch
% vengono rappresentate la base robot, le terne associate ai giunti e la terna finale solidale al lettino:

disframe(paramsCouch.T0w,L,'s')  % base robot
disframe(m_couch.T1w,L)
disframe(m_couch.T2w,L)
disframe(m_couch.T3w,L)
disframe(m_couch.T4w,L)
disframe(m_couch.T5w,L)
disframe(m_couch.T6w,L,'*')       % lettino

%% Rappresentazione tridimensionale delle superfici del CyberKnife

% base robot
Pb0_cyber = Cyber.base.P;
Pbw_cyber = paramsCyber.T0w*Pb0_cyber;
patch('vertices',Pbw_cyber(1:3,:)','faces',Cyber.base.faces, ...
    'facecolor',0.95*[1 0.41 0.16],'facealpha',0.8, ...
    'edgecolor','none')

% membro 1
P11_cyber = Cyber.link(1).P;
P1w_cyber = m_cyber.T1w*P11_cyber;
patch('vertices',P1w_cyber(1:3,:)','faces',Cyber.link(1).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 2
P22_cyber = Cyber.link(2).P;
P2w_cyber = m_cyber.T2w*P22_cyber;
patch('vertices',P2w_cyber(1:3,:)','faces',Cyber.link(2).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 3
P33_cyber = Cyber.link(3).P;
P3w_cyber = m_cyber.T3w*P33_cyber;
patch('vertices',P3w_cyber(1:3,:)','faces',Cyber.link(3).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 4
P44_cyber = Cyber.link(4).P;
P4w_cyber = m_cyber.T4w*P44_cyber;
patch('vertices',P4w_cyber(1:3,:)','faces',Cyber.link(4).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 5
P55_cyber = Cyber.link(5).P;
P5w_cyber = m_cyber.T5w*P55_cyber;
patch('vertices',P5w_cyber(1:3,:)','faces',Cyber.link(5).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% utensile
Pt6_cyber = Cyber.tool.P;
Ptw_cyber = m_cyber.T6w*Pt6_cyber;
patch('vertices',Ptw_cyber(1:3,:)','faces',Cyber.tool.faces, ...
    'facecolor',0.95*[1 0.41 0.16],'facealpha',0.8, ...
    'edgecolor','none')

%% Rappresentazione tridimensionale delle superfici del RoboCouch

% base robot
Pb0_couch = Couch.base.P;
Pbw_couch = paramsCouch.T0w*Pb0_couch;
patch('vertices',Pbw_couch(1:3,:)','faces',Couch.base.faces, ...
    'facecolor',0.95*[0.2 0.5 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 1
P11_couch = Couch.link(1).P;
P1w_couch = m_couch.T1w*P11_couch;
patch('vertices',P1w_couch(1:3,:)','faces',Couch.link(1).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 2
P22_couch = Couch.link(2).P;
P2w_couch = m_couch.T2w*P22_couch;
patch('vertices',P2w_couch(1:3,:)','faces',Couch.link(2).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 3
P33_couch = Couch.link(3).P;
P3w_couch = m_couch.T3w*P33_couch;
patch('vertices',P3w_couch(1:3,:)','faces',Couch.link(3).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 4
P44_couch = Couch.link(4).P;
P4w_couch = m_couch.T4w*P44_couch;
patch('vertices',P4w_couch(1:3,:)','faces',Couch.link(4).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 5
P55_couch = Couch.link(5).P;
P5w_couch = m_couch.T5w*P55_couch;
patch('vertices',P5w_couch(1:3,:)','faces',Couch.link(5).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% lettino (sistema 6)
Pt6_couch = Couch.tool.P;
Ptw_couch = m_couch.T6w*Pt6_couch;
patch('vertices',Ptw_couch(1:3,:)','faces',Couch.tool.faces, ...
    'facecolor',0.95*[0.2 0.5 1],'facealpha',0.8, ...
    'edgecolor','none')

light



% punto target
 plot3(Ptargetw(1),Ptargetw(2),Ptargetw(3), ...
    'ro','MarkerFaceColor','r','MarkerSize',8);

 % punto di via
plot3(Ttw_via(1,4),Ttw_via(2,4),Ttw_via(3,4), ...
    'd','MarkerSize',10, ...
    'MarkerEdgeColor','k', ...
    'MarkerFaceColor','y', ...
    'LineWidth',1.5);

text(Ttw_via(1,4),Ttw_via(2,4),Ttw_via(3,4)+160, ...
    'Punto di via', ...
    'Color',[0.5 0 0.6], ...
    'FontWeight','bold', ...
    'FontSize',11);
    drawnow
    pause(dt)


     % grab immagine
     IM = getframe(hf);
     writeVideo(video,IM.cdata)

end

%% Pianificazione del moto del Cyberknife nello spazio operativo
% punto robot Couch
m_couch = fwdkinCouch(q_couch_fin,paramsCouch);
Ptargetw = m_couch.T6w * Ptarget6; % posizione del target nel sistema di riferimento globale

% Punti del percorso nel sistema world
P1 = Ttw_ini(1:3,4); % posizione iniziale
P2 = Ttw_via(1:3,4); % via-point
P3 = Ttw_des(1:3,4); % posizione finale in corrispondenza del target

P = [P1 P2 P3]; % organizzazione dei punti in una matrice

% Orientamento utensile finale desiderato
R = Ttw_des(1:3,1:3);

% Definizione della durata di ciascun tratto e del passo temporale usato per la simulazione
T = 1;                  %[s]
tCyber = 0:dt:T;
tauCyber = tCyber/T;
sigmaCyber = 3*tauCyber.^2 - 2*tauCyber.^3;

% Traiettorie dei giunti e percorso utensile
Q_cyber = []; % configurazioni articolari del Cyber
tempoCyber = []; % tempi relativi a ciascuna configurazione
Ptraiettoria = []; % traiettoria cartesiana percorsa dall'utensile

%% Simulazione moto Cyber
% suddivisione del percorso in due tratti
% 1 - dalla posa iniziale al via-point
% 2 - dal via-point alla posa finale
% per ciascun tratto si procede a calcolare la traiettoria cartesiana dell'utensile
% mediante interpolazione cubica tra i punti estremi
for tratto = 1:2

    Pi = P(:,tratto);
    Pf = P(:,tratto+1);

    for k = 1:length(tCyber)

        % posizione cartesiana della terna utensile
        posizione = Pi + (Pf-Pi)*sigmaCyber(k); % legge cubica di interpolazione

         % definizione dell'orientamento utensile
         if tratto == 1
         % rotazione su y utensile nel primo tratto
        angolo = angoloIniziale*(1-sigmaCyber(k));
        else
         % orientamento finale
        angolo = 0;
        end
    
Trot = transY(angolo);

% Terna utensile
Ttw = eye(4);
Ttw(1:3,1:3) = R * Trot(1:3,1:3);
Ttw(1:3,4) = posizione;

        % Cinematica inversa e diretta di posizione
        % calcolo della configurazione articolare del Cyber corrispondente alla 
        % posa cartesiana desiderata dell'utensile: 
        q_cyber = invkinCyber(Ttw,paramsCyber,conf);
        m_cyber = fwdkinCyber(q_cyber,paramsCyber);

        % memorizzazione traiettorie
        Q_cyber(:,end+1) = q_cyber(:);
        tempoCyber(end+1) = (tratto-1)*T + tCyber(k);
        Ptraiettoria(:,end+1) = m_cyber.Ttw(1:3,4);

        % azzeramento disegno
        cla
        hold on

     % linee modello

line(m_cyber.Pw(1,:),m_cyber.Pw(2,:),m_cyber.Pw(3,:), ...
    'linestyle','--','color','b','linewidth',1)

line(m_couch.Pw(1,:),m_couch.Pw(2,:),m_couch.Pw(3,:), ...
    'linestyle','--','color','r','linewidth',1)
% segmento utensile-target
%line([Ttw_des(1,4),Ptargetw(1)],[Ttw_des(2,4),Ptargetw(2)], [Ttw_des(3,4),Ptargetw(3)],  'Color','m','LineWidth',2);

%% Terne di riferimento Cyber

disframe(eye(4),2*L,'o')          % disegno
disframe(paramsCyber.T0w,L,'s')  % base robot
disframe(m_cyber.T1w,L)
disframe(m_cyber.T2w,L)
disframe(m_cyber.T3w,L)
disframe(m_cyber.T4w,L)
disframe(m_cyber.T5w,L)
disframe(m_cyber.T6w,L)
Raggio(m_cyber.Ttw,50*L,'.')       % utensile

disframe(m_cyber.Ttw,150,'*');

%% Terne di riferimento Couch

disframe(paramsCouch.T0w,L,'s')  % base robot
disframe(m_couch.T1w,L)
disframe(m_couch.T2w,L)
disframe(m_couch.T3w,L)
disframe(m_couch.T4w,L)
disframe(m_couch.T5w,L)
disframe(m_couch.T6w,L,'*')       % lettino

%% Superfici CyberKnife

% base robot
Pb0_cyber = Cyber.base.P;
Pbw_cyber = paramsCyber.T0w*Pb0_cyber;
patch('vertices',Pbw_cyber(1:3,:)','faces',Cyber.base.faces, ...
    'facecolor',0.95*[1 0.41 0.16],'facealpha',0.8, ...
    'edgecolor','none')

% membro 1
P11_cyber = Cyber.link(1).P;
P1w_cyber = m_cyber.T1w*P11_cyber;
patch('vertices',P1w_cyber(1:3,:)','faces',Cyber.link(1).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 2
P22_cyber = Cyber.link(2).P;
P2w_cyber = m_cyber.T2w*P22_cyber;
patch('vertices',P2w_cyber(1:3,:)','faces',Cyber.link(2).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 3
P33_cyber = Cyber.link(3).P;
P3w_cyber = m_cyber.T3w*P33_cyber;
patch('vertices',P3w_cyber(1:3,:)','faces',Cyber.link(3).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 4
P44_cyber = Cyber.link(4).P;
P4w_cyber = m_cyber.T4w*P44_cyber;
patch('vertices',P4w_cyber(1:3,:)','faces',Cyber.link(4).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 5
P55_cyber = Cyber.link(5).P;
P5w_cyber = m_cyber.T5w*P55_cyber;
patch('vertices',P5w_cyber(1:3,:)','faces',Cyber.link(5).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% utensile
Pt6_cyber = Cyber.tool.P;
Ptw_cyber = m_cyber.T6w*Pt6_cyber;
patch('vertices',Ptw_cyber(1:3,:)','faces',Cyber.tool.faces, ...
    'facecolor',0.95*[1 0.41 0.16],'facealpha',0.8, ...
    'edgecolor','none')

%% Superfici RoboCouch

% base robot
Pb0_couch = Couch.base.P;
Pbw_couch = paramsCouch.T0w*Pb0_couch;
patch('vertices',Pbw_couch(1:3,:)','faces',Couch.base.faces, ...
    'facecolor',0.95*[0.2 0.5 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 1
P11_couch = Couch.link(1).P;
P1w_couch = m_couch.T1w*P11_couch;
patch('vertices',P1w_couch(1:3,:)','faces',Couch.link(1).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 2
P22_couch = Couch.link(2).P;
P2w_couch = m_couch.T2w*P22_couch;
patch('vertices',P2w_couch(1:3,:)','faces',Couch.link(2).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 3
P33_couch = Couch.link(3).P;
P3w_couch = m_couch.T3w*P33_couch;
patch('vertices',P3w_couch(1:3,:)','faces',Couch.link(3).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 4
P44_couch = Couch.link(4).P;
P4w_couch = m_couch.T4w*P44_couch;
patch('vertices',P4w_couch(1:3,:)','faces',Couch.link(4).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% membro 5
P55_couch = Couch.link(5).P;
P5w_couch = m_couch.T5w*P55_couch;
patch('vertices',P5w_couch(1:3,:)','faces',Couch.link(5).faces, ...
    'facecolor',0.95*[1 1 1],'facealpha',0.8, ...
    'edgecolor','none')

% lettino (sistema 6)
Pt6_couch = Couch.tool.P;
Ptw_couch = m_couch.T6w*Pt6_couch;
patch('vertices',Ptw_couch(1:3,:)','faces',Couch.tool.faces, ...
    'facecolor',0.95*[0.2 0.5 1],'facealpha',0.8, ...
    'edgecolor','none')

light


        % percorso utensile
        plot3(Ptraiettoria(1,:), ...
              Ptraiettoria(2,:), ...
              Ptraiettoria(3,:), ...
              'm','LineWidth',2);
 plot3(Ptargetw(1),Ptargetw(2),Ptargetw(3), ...
   'ro','MarkerFaceColor','r','MarkerSize',8);

 % punto di via
plot3(Ttw_via(1,4),Ttw_via(2,4),Ttw_via(3,4), 'd','MarkerSize',10, 'MarkerEdgeColor','k','MarkerFaceColor','y','LineWidth',1.5);

text(Ttw_via(1,4),Ttw_via(2,4),Ttw_via(3,4)+160, 'Punto di via','Color',[0.5 0 0.6]);
        drawnow
        pause(dt)
           %grab immagine
     IM = getframe(hf);
     writeVideo(video,IM.cdata)

    end
end
 %chiusura video
 video.close

%% Grafici dei giunti Couch

figure(2)
clf

for j = 1:6

    subplot(3,2,j)
    plot(t,Q_couch(j,:))
    grid on
    xlabel('Tempo [s]')
    xlim([0,t(end)])

    if j == 1
        ylabel('q_1 [mm]')
    else
        ylabel(sprintf('q_%d [gradi]',j))
    end

    title(sprintf('Giunto %d Couch',j))

end
exportgraphics(gcf,'Grafici_Andamento_Giunti_Couch.jpg')

%% Grafici dei giunti Cyber

figure(3)
clf

for j = 1:6

    subplot(3,2,j)
    plot(tempoCyber,Q_cyber(j,:))
    grid on
    xlabel('Tempo [s]')
    ylabel(sprintf('q_%d [gradi]',j))
    title(sprintf('Giunto %d Cyber',j))

end
exportgraphics(gcf,'Grafici_Andamento_Giunti_Cyber.jpg')


%% Inseguimento del target
% simulazione di un ulteriore moto del RoboCouch, a partire dalla configurazione finale 
% raggiunta nella fase precedente - pianificazione nello spazio dei giunti punto-punto 

% punti iniziale e finale del Couch
q_follow_ini = q_couch_fin;
q_follow_fin = q_follow_ini + [150,30,0,0,0,0]; % spostamento dei primi due giunti

% Pianificazione P-P ai giunti
Tfollow = 3;                 %[s]
tFollow = 0:dt:Tfollow;
Nfollow = length(tFollow);

% Legge adimensionale normalizzata sigma
tauFollow = tFollow/Tfollow;
sigmaFollow = 3*tauFollow.^2 - 2*tauFollow.^3;

% Traiettoria dei giunti Couch
Q_couch_follow = q_follow_ini(:) ...
    + (q_follow_fin(:)-q_follow_ini(:))*sigmaFollow;

Q_cyber_follow = zeros(6,Nfollow);

% Creazione figura

L = 80; %[mm]

hfFollow = figure(4);

% Inizializzazione video

video = VideoWriter('videoFollow_cyber_to_couch','MPEG-4');
video.FrameRate = 30; %[fps]
video.Quality = 100; %[%]

video.open;


clf
hfFollow.Name = 'CyberKnife - Inseguimento del target';
hfFollow.NumberTitle = 'off';
hfFollow.Color = 'w';

% assi
axFollow = axes('Parent',hfFollow);
hold on
axis equal
view(30,20)
grid on
rotate3d on

xlabel('x [mm]')
ylabel('y [mm]')
zlabel('z [mm]')
title('Movimento del Couch e inseguimento del Cyber')

xlim([-500 7500])
ylim([-2500 2500])
zlim([-500 3500])

% Simulazione

for i = 1:Nfollow

    % cinematica diretta di posizione Couch
    q_couch = Q_couch_follow(:,i);
    m_couch = fwdkinCouch(q_couch,paramsCouch);

    % target nel sistema world
    Ptargetw = m_couch.T6w * Ptarget6;

    % terna utensile nel sistema world
    % Tt6_des costante
    Ttw_follow = m_couch.T6w * Tt6_des;

    % cinematica inversa e diretta di posizione Cyber
    q_cyber = invkinCyber(Ttw_follow,paramsCyber,conf);
    m_cyber = fwdkinCyber(q_cyber,paramsCyber);

    Q_cyber_follow(:,i) = q_cyber(:);

    % azzeramento disegno
    set(groot,'CurrentFigure',hfFollow);
    set(hfFollow,'CurrentAxes',axFollow);
    cla(axFollow)
    hold(axFollow,'on')

    % linee modello

    line(m_cyber.Pw(1,:),m_cyber.Pw(2,:),m_cyber.Pw(3,:), ...
        'linestyle','--','color','b','linewidth',1)

    line(m_couch.Pw(1,:),m_couch.Pw(2,:),m_couch.Pw(3,:), ...
        'linestyle','--','color','r','linewidth',1)

    % terne di riferimento

    disframe(eye(4),2*L,'o')

    disframe(paramsCyber.T0w,L,'s')
    disframe(m_cyber.T1w,L)
    disframe(m_cyber.T2w,L)
    disframe(m_cyber.T3w,L)
    disframe(m_cyber.T4w,L)
    disframe(m_cyber.T5w,L)
    disframe(m_cyber.T6w,L)
    disframe(m_cyber.Ttw,L,'*')

    disframe(paramsCouch.T0w,L,'s')
    disframe(m_couch.T1w,L)
    disframe(m_couch.T2w,L)
    disframe(m_couch.T3w,L)
    disframe(m_couch.T4w,L)
    disframe(m_couch.T5w,L)
    disframe(m_couch.T6w,L,'*')

    % basi robot

    Pbw_cyber = paramsCyber.T0w * Cyber.base.P;
    patch('vertices',Pbw_cyber(1:3,:)', ...
        'faces',Cyber.base.faces, ...
        'facecolor',0.95*[1 0.41 0.16], ...
        'facealpha',0.8,'edgecolor','none')

    Pbw_couch = paramsCouch.T0w * Couch.base.P;
    patch('vertices',Pbw_couch(1:3,:)', ...
        'faces',Couch.base.faces, ...
        'facecolor',0.95*[0.2 0.5 1], ...
        'facealpha',0.8,'edgecolor','none')

    % membri da 1 a 5

    terneCyber = {m_cyber.T1w,m_cyber.T2w,m_cyber.T3w, ...
                  m_cyber.T4w,m_cyber.T5w};

    terneCouch = {m_couch.T1w,m_couch.T2w,m_couch.T3w, ...
                  m_couch.T4w,m_couch.T5w};

    for j = 1:5

        Pjw_cyber = terneCyber{j} * Cyber.link(j).P;
        patch('vertices',Pjw_cyber(1:3,:)', ...
            'faces',Cyber.link(j).faces, ...
            'facecolor',0.95*[1 1 1], ...
            'facealpha',0.8,'edgecolor','none')

        Pjw_couch = terneCouch{j} * Couch.link(j).P;
        patch('vertices',Pjw_couch(1:3,:)', ...
            'faces',Couch.link(j).faces, ...
            'facecolor',0.95*[1 1 1], ...
            'facealpha',0.8,'edgecolor','none')

    end

    % utensile e lettino

    Ptw_cyber = m_cyber.T6w * Cyber.tool.P;
    patch('vertices',Ptw_cyber(1:3,:)', ...
        'faces',Cyber.tool.faces, ...
        'facecolor',0.95*[1 0.41 0.16], ...
        'facealpha',0.8,'edgecolor','none')

    Ptw_couch = m_couch.T6w * Couch.tool.P;
    patch('vertices',Ptw_couch(1:3,:)', ...
        'faces',Couch.tool.faces, ...
        'facecolor',0.95*[0.2 0.5 1], ...
        'facealpha',0.8,'edgecolor','none')

    % punto target

    plot3(Ptargetw(1),Ptargetw(2),Ptargetw(3), ...
        'ro','MarkerFaceColor','r','MarkerSize',8)

    % fascio lungo la z utensile
    Pfascio = m_cyber.Ttw * [0;0;distanza;1];

    line([m_cyber.Ttw(1,4),Pfascio(1)], ...
         [m_cyber.Ttw(2,4),Pfascio(2)], ...
         [m_cyber.Ttw(3,4),Pfascio(3)], ...
         'Color','m','LineWidth',2)

    title('Inseguimento del target')

    light
    drawnow
    pause(dt)
     %grab immagine
     IM = getframe(hfFollow);
     writeVideo(video,IM.cdata)

end


% chiusura video
video.close