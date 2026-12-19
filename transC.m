function T = transC(x,y,z,alfa,beta,gamma)
% calcola la trasformazione con traslazione + Cardano
% gli angoli devono essere espressi in gradi

T = transP(x,y,z)*transZ(gamma)*transY(beta)*transX(alfa);