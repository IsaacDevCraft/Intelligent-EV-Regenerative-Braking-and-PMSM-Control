function k=Evaluate_Fuzzy_Lookup(controller,z,soc)
%EVALUATE_FUZZY_LOOKUP Bilinear interpolation of a prepared fuzzy surface.
zAxis=controller.lookupZ;
socAxis=controller.lookupSOC;
zIndex=min(max((z-zAxis(1))/controller.lookupGridStep(1),0),numel(zAxis)-1);
socIndex=min(max((soc-socAxis(1))/controller.lookupGridStep(2),0),numel(socAxis)-1);
i=min(floor(zIndex)+1,numel(zAxis)-1);
j=min(floor(socIndex)+1,numel(socAxis)-1);
fz=zIndex-(i-1);
fs=socIndex-(j-1);
surface=controller.lookupK;
k=(1-fz)*((1-fs)*surface(i,j)+fs*surface(i,j+1))+ ...
    fz*((1-fs)*surface(i+1,j)+fs*surface(i+1,j+1));
k=min(max(k,0),1);
end
