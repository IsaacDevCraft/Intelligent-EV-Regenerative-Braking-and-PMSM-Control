function controller = Prepare_Fuzzy_Controller(controller,P,dz,ds,window)
%PREPARE_FUZZY_CONTROLLER Precompute a dense Mamdani surface for fast time stepping.
% The inference surface is bilinearly interpolated during EV_Step. The exact
% sampled Mamdani implementation remains in Fuzzy_Inference for comparison.
if nargin<3 || isempty(dz), dz=0.0025; end
if nargin<4 || isempty(ds), ds=0.0025; end
if nargin<5, window=[]; end
if ~strcmpi(controller.type,'fuzzy') || isfield(controller,'lookupK'), return; end
% Final-validation surfaces are reused across the repeated robustness cases.
% The coarser optimizer screening surfaces are intentionally not cached so
% thousands of unique candidate rule maps cannot grow memory without bound.
persistent fineMapKeys fineMapValues
cacheFineMap=dz<=0.005 && ds<=0.005 && isempty(window);
if cacheFineMap
    if isempty(fineMapKeys), fineMapKeys={}; fineMapValues={}; end
    mfSignature=jsonencode({P.fuzzy.zMF,P.fuzzy.socMF,P.fuzzy.kMF});
    cacheKey=[mat2str(controller.rules(:)') '|' num2str(dz,17) '|' ...
        num2str(ds,17) '|' mfSignature];
    cachedIndex=find(strcmp(fineMapKeys,cacheKey),1);
    if ~isempty(cachedIndex)
        cached=fineMapValues{cachedIndex};
        controller.lookupZ=cached.lookupZ;
        controller.lookupSOC=cached.lookupSOC;
        controller.lookupK=cached.lookupK;
        controller.lookupGridStep=[dz ds];
        return
    end
end
zAxis=0:dz:0.7; socAxis=0.3:ds:0.9; x=linspace(0,1,201);
if ~isempty(window)
    zAxis=zAxis(window(1,1):window(1,2));
    socAxis=socAxis(window(2,1):window(2,2));
end
[Z,SOC]=ndgrid(zAxis,socAxis); z=Z(:); soc=SOC(:); n=numel(z);
muZ=zeros(n,5); muSOC=zeros(n,5);
for i=1:5
    muZ(:,i)=mf_values(z,P.fuzzy.zMF{i});
    muSOC(:,i)=mf_values(soc,P.fuzzy.socMF{i});
end
firing=zeros(n,5);
for iz=1:5
    for is=1:5
        term=controller.rules(iz,is);
        firing(:,term)=max(firing(:,term),min(muZ(:,iz),muSOC(:,is)));
    end
end
outMF=zeros(numel(x),5);
for k=1:5, outMF(:,k)=mf_values(x(:),P.fuzzy.kMF{k}); end
aggregate=zeros(n,numel(x));
for k=1:5
    aggregate=max(aggregate,min(firing(:,k),outMF(:,k)'));
end
area=trapz(x,aggregate,2);
moment=trapz(x,aggregate.*x,2);
surface=reshape(moment./max(area,eps),numel(zAxis),numel(socAxis));
surface=min(max(surface,0),1);
controller.lookupZ=zAxis;
controller.lookupSOC=socAxis;
controller.lookupK=surface;
controller.lookupGridStep=[dz ds];
if cacheFineMap
    if numel(fineMapKeys)>=16
        fineMapKeys(1)=[]; fineMapValues(1)=[];
    end
    fineMapKeys{end+1}=cacheKey;
    fineMapValues{end+1}=struct('lookupZ',zAxis,'lookupSOC',socAxis,'lookupK',surface);
end
end

function mu=mf_values(x,mf)
p=mf.p;
if strcmp(mf.type,'trimf')
    mu=max(min((x-p(1))./(p(2)-p(1)+eps),(p(3)-x)./(p(3)-p(2)+eps)),0);
else
    rise=(x-p(1))./(p(2)-p(1)+eps);
    fall=(p(4)-x)./(p(4)-p(3)+eps);
    mu=max(min(min(rise,1),min(fall,1)),0);
    mu(x>=p(2)&x<=p(3))=1;
end
mu=min(max(mu,0),1);
end
