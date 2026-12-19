function q = invkinCyber(Ttw,par,conf)
% modello cinematico inverso Cyberknife

% matrice A
A = invT(par.T0w)*Ttw*invT(par.Ttn);

% centro della terna 5
d6 = par.d6;
xP = A(1,4)-d6*A(1,3);
yP = A(2,4)-d6*A(2,3);
zP = A(3,4)-d6*A(3,3);

th = [0 0 0 0 0 0];

% calcolo dell'angolo th1
if conf.righty == 0
    th(1) = atan2d(yP,xP);
else
    th(1) = atan2d(yP,xP) + 180;
end

% lunghezze dei link [mm]
a1 = par.a1;
a2 = par.a2;
a3 = par.a3;
d1 = par.d1;
d4 = par.d4;

% centro polso in terna 1'
zP1 = zP - d1;
xP1 = sqrt(xP^2+yP^2);
if conf.righty == 0
    xP11 = xP1 - a1;
else
    xP11 = -xP1 -a1;
end

% calcolo di th2 e th3. default config a braccio alto
PO2_2 = xP11^2+zP1^2;
PO3_2 = d4^2+a3^2;
if sqrt(PO2_2) > a2+sqrt(PO3_2)
    q = -1;
else
    k = (PO2_2-a2^2-PO3_2)/2/a2;
    beta = acosd((PO2_2+a2^2-PO3_2)/2/a2/sqrt(PO2_2));
    
    % angoli 2 e 3
    if conf.righty == 0 % braccio sinistro
        if conf.below == 0
            th(2) = -atan2d(zP1,xP11)-beta;
            th(3) = atan2d(sqrt(PO3_2-k^2),k)-atan2d(d4,a3);
        else
            th(2) = -atan2d(zP1,xP11)+beta;
            th(3) = atan2d(-sqrt(PO3_2-k^2),k)-atan2d(d4,a3);
        end
    else % braccio destro
        if conf.below == 0
            th(2) = -atan2d(zP1,xP11)+beta;
            th(3) = atan2d(-sqrt(PO3_2-k^2),k)-atan2d(d4,a3);
        else
            th(2) = -atan2d(zP1,xP11)-beta;
            th(3) = atan2d(sqrt(PO3_2-k^2),k)-atan2d(d4,a3);
        end
    end
    
    % completamento della cinematica per il polso sferico
    B = transZ(-(th(2)+th(3)))*transX(90)*transZ(-th(1))*A;
    
    % calcolo angoli
    if B(1,3)==0 && B(3,3)==0 % polso allineato
        % th4 e th5
        th(4) = 0; % è arbitrario
        th(5) = 180*(B(2,3)<0);
        % th6
        C = transZ(-th(4))*transX(90)*B;
        th(6) = atan2d(C(2,1),C(2,2));
    else
        % th4
        if B(3,3)==0
            th(4) = 0;
        else
            th(4) = atan2d(B(3,3),-B(1,3));
        end
        if conf.flip == 1
            th(4) = th(4) + 180;
        end
        % th5 e th6
        C = transZ(-th(4))*transX(90)*B;
        th(5) = atan2d(-C(1,3),C(3,3));
        th(6) = atan2d(C(2,1),C(2,2));
    end
    
    % correzione range angoli [-180;180]
    q = atan2d(sind(th),cosd(th)); %[-180;180]
    
end

