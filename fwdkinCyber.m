function m = fwdkinCyber(q,p)
% cinematica diretta di posizione Cyberknife

% trasformazioni relative [Ti,i-1]
m.T10 = transDH(p.alpha0,p.a0,q(1),p.d1);
m.T21 = transDH(p.alpha1,p.a1,q(2),p.d2);
m.T32 = transDH(p.alpha2,p.a2,q(3),p.d3);
m.T43 = transDH(p.alpha3,p.a3,q(4),p.d4);
m.T54 = transDH(p.alpha4,p.a4,q(5),p.d5);
m.T65 = transDH(p.alpha5,p.a5,q(6),p.d6);


% trasformazioni assolute [Tiw]
m.T1w = p.T0w*m.T10;
m.T2w = m.T1w*m.T21;
m.T3w = m.T2w*m.T32;
m.T4w = m.T3w*m.T43;
m.T5w = m.T4w*m.T54;
m.T6w = m.T5w*m.T65;

% trasformazione utensile
m.Ttw = m.T6w*p.Ttn;

% punti per linee modello
m.Pw = [p.T0w(:,4), m.T1w(:,4), m.T2w(:,4), m.T3w(:,4),  m.T4w(:,4),  m.T5w(:,4),  m.T6w(:,4), m.Ttw(:,4)];


