function Raggio(T,L,m)
% disegna una terna definita da T rispetto al sistema del disegno

% estremi dei segmenti da disegnare
Pw = T*[[0;0;0;1] [L;0;0;1] [0;L;0;1] [0;0;L;1]];

% marker assi (se non fornito in ingresso, mette a 'none')
if nargin<3
    m = 'none';
end

% linea asse Z
line(Pw(1,[1 4]),Pw(2,[1 4]),Pw(3,[1 4]),'color','b','linewidth',1,'marker',m)