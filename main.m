route;

% Number of vehicles under consideration
nVehicle=5;

% Link State Probability Model - Parameter Settings:
lambda_S = 0.001; pLosThresh=0.1;

% Load the vehicle's route from the corresponding columns in the data set
% NOTE: We assume that the vehicle does not move significantly along the z-axis
for iVeh=1:nVehicle
    if iVeh~=indexVehMinSamples
        VehPositions{iVeh}(nMinSampOfAllRoutes+1:end,:) = [];
    end
    VehicleRoute{iVeh} = VehPositions{iVeh}(:,[1 2]);
    
    % For all Distance Steps: Azimuth and Elevation angle as seen from MS
    DistanceVector{iVeh} = repmat(BaseStationPosition,...
        [nMinSampOfAllRoutes 1]) - VehPositions{iVeh};
    
    %%%% Link State Probabilities %%%%
    % First we compute the Tx Antenna-Rx Antenna Separation %
    % Base Station Height > Vehicle Antenna's Height %
    TxRxSep{iVeh}=sqrt(sum(DistanceVector{iVeh}.^2,2));
    P_LOS{iVeh} = (1-exp(-4*TxRxSep{iVeh}*lambda_S))./(4*TxRxSep{iVeh}*lambda_S);
    p_B{iVeh} = 1 - P_LOS{iVeh};
    linkState{iVeh}=(P_LOS{iVeh}>pLosThresh);
    
    % Azimuth Angle: IN DEGREE
    Theta{iVeh} = (180/pi)*atan2(DistanceVector{iVeh}(:,2),DistanceVector{iVeh}(:,1));
    % Elevation Angle: IN DEGREE
    Phi{iVeh} = (180/pi)*atan(DistanceVector{iVeh}(:,3)./...
        sqrt(sum(DistanceVector{iVeh}(:,[1 2]).^2,2)));
    
    ThetaBS{iVeh} = (180+Theta{iVeh}); ThetaMS{iVeh} = (Theta{iVeh});
    PhiBS{iVeh} = 90+Phi{iVeh}; PhiMS{iVeh} = -Phi{iVeh};
end

%% Plot the vehicle's movement along the route + beam alignment directions
figure('name','1','units','normalized','outerposition',[0 0 1 1])
%figure(1)

% %% Set up the movie.
% writerObj = VideoWriter('out.avi'); % Name it.
% writerObj.FrameRate = 60; % How many frames per second.
% open(writerObj);

for iNum=1:nMinSampOfAllRoutes
    clf;
    img = imread('map.png'); imagesc([50 1069],[-50 620],flipud(img));
    hold on
    for iVeh=1:nVehicle
        if linkState{iVeh}(iNum)~=0
            % Plot the beam pattern of the BS
            P = plotArc(((180+Theta{iVeh}(iNum))*(pi/180)),...
                ((180+(15+Theta{iVeh}(iNum)))*(pi/180)),BaseStationPosition(1),...
                BaseStationPosition(2),20);
            set(P,'edgecolor','k','linewidth',1)
            % Plot the vehicle's route
            plot(VehicleRoute{iVeh}(:,1),VehicleRoute{iVeh}(:,2),'-r','LineWidth',3)
            set(gca,'ydir','normal');
            % Plot the beam pattern of the MS
            P = plotArc((Theta{iVeh}(iNum)*(pi/180)),...
                ((15+Theta{iVeh}(iNum))*(pi/180)),VehicleRoute{iVeh}(iNum,1),...
                VehicleRoute{iVeh}(iNum,2),20);
            set(P,'edgecolor','k','linewidth',1)
            rectangle('Position',[VehicleRoute{iVeh}(iNum,1)-5 VehicleRoute{iVeh}(iNum,2)-5 10 10],...
                'FaceColor','y','EdgeColor','c','LineWidth',1)
            % Plot the LoS component: MS and BS beams perfectly aligned
            AX=plot([VehicleRoute{iVeh}(iNum,1) BaseStationPosition(1)], [VehicleRoute{iVeh}(iNum,2)...
                BaseStationPosition(2)],'-b','LineWidth',1);
            ax = ancestor(AX, 'axes');
            yrule = ax.YAxis;xrule = ax.XAxis;
            % Change properties of the ruler
            yrule.FontSize = 18; xrule.FontSize = 18;
            % Add title and axis labels
            title(['Vehicular Communication Time Elapsed = ',int2str(iNum),' seconds'],'FontSize',12,'FontName','Arial','FontWeight','bold')
            xlabel('Distance','FontSize',12,'FontName','Arial','FontWeight','bold')
            ylabel('SISO Multihop','FontSize',12,'FontName','Arial','FontWeight','bold')
            % Add a legend
            h=legend('V2I', 'Vehicle''s Route');
            set(h,'FontSize',12,'FontName','Arial','FontWeight','bold');
            axis tight
            % Simulate the movement by pausing continually
            pause(0.025)
            %             frame = getframe(gcf); % 'gcf' can handle if you zoom in to take a movie.
            %             writeVideo(writerObj, frame);
        end
    end
end

hold off

N = 10^4; % Block size
theta=randn(1);
snr = 0:2:15; % SNR values

bit_error=zeros(1,length(snr));
bit_error1=zeros(1,length(snr));
bit_error2=zeros(1,length(snr));
bit_error3=zeros(1,length(snr));

MT = 4; % Number of transmitters
MR = 4;

phi=(1/2)*[1 exp((-1i*pi)/8) exp((-1i*2*pi)/8) exp((-1i*3*pi)/8);1 exp((-1i*5*pi)/4) exp((-1i*10*pi)/8) exp((-1i*15*pi)/8);1 exp((-1i*9*pi)/8) exp((-1i*18*pi)/8) exp((-1i*27*pi)/8);1 exp((-1i*13*pi)/8) exp((-1i*26*pi)/8) exp((-1i*39*pi)/8)];
for i = 1:length(snr)
    sum1=0;
    for in=1:N
        p = rand(4,1)>0.5;
        s = 2*p-1 ;
        x=phi*s;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        r1=normrnd(1*cos(theta),1,[MT,MR]);
        r2=normrnd(1*sin(theta),1,[MT,MR]);
        h = 1/sqrt(2)*sqrt(r1^2+r2^2);
        
        r1=normrnd(1*cos(theta),1,[MT,MR]);
        r2=normrnd(1*sin(theta),1,[MT,MR]);
        n =  1/sqrt(2)*sqrt(r1^2+r2^2);
       
        y=h*lcf ;
        
        y = y + 10^(-snr(i)/20)*n ;
        
        %decoding
        sHat0 = [-1 ; -1; -1 ;-1];
        x=phi*sHat0;
     lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0000=h*lcf;
        j0000=abs(y - y0000);
        j0000=sum(sum(j0000,2),1);
        
        sHat1=[-1 ;-1;-1 ; 1];
        x=phi*sHat1;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0001=h*lcf;
        j0001=sum(sum(abs(y-y0001),2),1);
        
        sHat2=[-1;-1;1 ; -1];
        x=phi*sHat2;
      lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0010=h*lcf;
        j0010=sum(sum(abs(y - y0010),2),1);
        
        sHat3=[-1;-1;1 ;1];
        x=phi*sHat3;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0011 = h*lcf;
        j0011=sum(sum(abs(y- y0011),2),1);
        
             sHat4=[-1;1;-1 ;-1];
        x=phi*sHat4;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0100 = h*lcf;
        j0100=sum(sum(abs(y- y0100),2),1);
        
             sHat5=[-1;1;-1 ;1];
        x=phi*sHat5;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0101 = h*lcf;
        j0101=sum(sum(abs(y- y0101),2),1);
        
             sHat6=[-1;1;1 ;-1];
        x=phi*sHat6;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0110 = h*lcf;
        j0110=sum(sum(abs(y- y0110),2),1);
        
             sHat7=[-1;1;1 ;1];
        x=phi*sHat7;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0111 = h*lcf;
        j0111=sum(sum(abs(y- y0111),2),1);
        
             sHat8=[1;-1;-1 ;-1];
        x=phi*sHat8;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1000 = h*lcf;
        j1000=sum(sum(abs(y- y1000),2),1);
        
        
             sHat9=[1;-1;-1 ;1];
        x=phi*sHat9;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1001 = h*lcf;
        j1001=sum(sum(abs(y- y1001),2),1);
        
             sHat10=[1;-1;1 ;-1];
        x=phi*sHat10;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1010 = h*lcf;
        j1010=sum(sum(abs(y- y1010),2),1);
        
             sHat11=[1;-1;1 ;1];
        x=phi*sHat11;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1011 = h*lcf;
        j1011=sum(sum(abs(y- y1011),2),1);
        
             sHat12=[1;1;-1 ;-1];
        x=phi*sHat12;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1100 = h*lcf;
        j1100=sum(sum(abs(y- y1100),2),1);
        
             sHat13=[1;1;-1 ;1];
        x=phi*sHat13;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1101 = h*lcf;
        j1101=sum(sum(abs(y- y1101),2),1);
         
            sHat14=[1;1;1 ;-1];
        x=phi*sHat14;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1110 = h*lcf;
        j1110=sum(sum(abs(y- y1110),2),1);
        
        
             sHat15=[1;1;1 ;1];
        x=phi*sHat15;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1111 = h*lcf;
        j1111=sum(sum(abs(y- y1111),2),1);
        
        
        s_demo=[0 0 0 0;0 0 0 1;0 0 1 0; 0 0 1 1;0 1 0 0;0 1 0 1;0 1 1 0;0 1 1 1;1 0 0 0;1 0 0 1;1 0 1 0;1 0 1 1;1 1 0 0;1  1 0 1;1 1 1 0;1 1 1 1];
        j=[j0000 j0001 j0010 j0011 j0100 j0101 j0110 j0111 j1000 j1001 j1010 j1011 j1100 j1101 j1110 j1111];
        [~ ,I]=min(j);
        s_xpctd=[s_demo(I,1);s_demo(I,2);s_demo(I,3);s_demo(I,4)];
        biter=sum(abs(p-s_xpctd),1);
        sum1=sum1+biter;
    end
    
bit_error(i)=sum1/N;    
    
end

MT=2;
MR=2;
phi2=(1/sqrt(2))*[1 exp((-1i*pi)/4);1 exp((-1i*5*pi)/4) ];

for i = 1:length(snr)
    sum1=0;
    for in=1:N
        p = rand(2,1)>0.5;
        s = 2*p-1 ;
        x=phi2*s;
        lcf=[x(1,1) 0 ; 0 x(2,1)];
        r1=normrnd(1*cos(theta),1,[MT,MR]);
        r2=normrnd(1*sin(theta),1,[MT,MR]);
        h =  1/sqrt(2)*sqrt(r1^2+r2^2);
        
        r1=normrnd(1*cos(theta),1,[MT,MR]);
        r2=normrnd(1*sin(theta),1,[MR,MT]);
        n =  1/sqrt(2)*sqrt(r1^2+r2^2);
        
        y=h*lcf ;
        y = y + 10^(-snr(i)/20)*n ;
        
        %decoding
        sHat0 = [-1 ; -1];
        x=phi2*sHat0;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y00=h*lcf;
        j00=abs(y - y00);
        j00=sum(sum(j00,2),1);
        
        sHat1 = [-1 ; 1];
        x=phi2*sHat1;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y01=h*lcf;
        j01=abs(y - y01);
        j01=sum(sum(j01,2),1); 
        
        sHat2 = [1 ; -1];
        x=phi2*sHat2;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y10=h*lcf;
        j10=abs(y - y10);
        j10=sum(sum(j10,2),1);
        
        sHat3 = [1 ; 1];
        x=phi2*sHat3;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y11=h*lcf;
        j11=abs(y - y11);
        j11=sum(sum(j11,2),1);
        
         s_demo=[0 0 ; 0 1; 1 0;  1 1];
        j=[j00 j01 j10 j11 ];
        [~ ,I]=min(j);
        s_xpctd=[s_demo(I,1);s_demo(I,2)];
        biter=sum(abs(p-s_xpctd),1);
        sum1=sum1+biter;
    end
    
bit_error1(i)=sum1/N;    
    
end


%%%%%%lcfB
MT =2; % Number of transmitters
MR = 2;

A=[1 exp((1i*pi)/4)];
 F=[0 0;0 0];
 for m= 1:1:MT
    for n=1:1:MR
a=m-1;
b=n-1;
        F(m,n)=exp(-2*pi*1i*a*b/MT); % F is a FFT twiddle factor matrix. 
    end
 end
phib=conj(F)*diag(A);

for i = 1:length(snr)
    sum1=0;
    for in=1:N
        p = rand(2,1)>0.5;
        s = 2*p-1 ;
        x=phib*s;
        lcf=[x(1,1) 0 ; 0 x(2,1)];
         r1=normrnd(1*cos(theta),1,[2,2]);
        r2=normrnd(1*sin(theta),1,[2,2]);
        
        h = 1/sqrt(2)*sqrt(r1^2+r2^2);
         r1=normrnd(1*cos(theta),1,[2,2]);
        r2=normrnd(1*sin(theta),1,[2,2]);
        
        n = 1/sqrt(2)*sqrt(r1^2+r2^2);
        
        y=h*lcf ;
        y = y + 10^(-snr(i)/20)*n ;
        
        %decoding
        sHat0 = [-1 ; -1];
        x=phib*sHat0;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y00=h*lcf;
        j00=abs(y - y00);
        j00=sum(sum(j00,2),1);
        
        sHat1 = [-1 ; 1];
        x=phib*sHat1;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y01=h*lcf;
        j01=abs(y - y01);
        j01=sum(sum(j01,2),1); 
        
        sHat2 = [1 ; -1];
        x=phib*sHat2;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y10=h*lcf;
        j10=abs(y - y10);
        j10=sum(sum(j10,2),1);
        
        sHat3 = [1 ; 1];
        x=phib*sHat3;
        lcf=[x(1,1) 0; 0 x(2,1)];
         y11=h*lcf;
        j11=abs(y - y11);
        j11=sum(sum(j11,2),1);
        
         s_demo=[0 0 ; 0 1; 1 0;  1 1];
        j=[j00 j01 j10 j11 ];
        [~ ,I]=min(j);
        s_xpctd=[s_demo(I,1);s_demo(I,2)];
        biter=sum(abs(p-s_xpctd),1);
        sum1=sum1+biter;
    end
    
bit_error2(i)=sum1/N;    
    
end


MT=4;
MR=4;

A=[1 exp((1i*pi)/8) exp((1i*pi*2)/8) exp((1i*pi*3)/8) ];
F=[0 0 0 0;0 0 0 0;0 0 0 0;0 0 0 0];
 for m= 1:1:MT
    for n=1:1:MT
a=m-1;
b=n-1;
        F(m,n)=exp(-2*pi*1i*a*b/MT); % F is a FFT twiddle factor matrix. 
    end
 end
phib=conj(F)*diag(A);

for i = 1:length(snr)
    sum1=0;
    for in=1:N
        p = rand(4,1)>0.5;
        s = 2*p-1 ;
        x=phi*s;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        r1=normrnd(1*cos(theta),1,[MT,MR]);
        r2=normrnd(1*sin(theta),1,[MT,MR]);
        h = 1/sqrt(2)*sqrt(r1^2+r2^2);
        
        r1=normrnd(1*cos(theta),1,[MT,MR]);
        r2=normrnd(1*sin(theta),1,[MT,MR]);
        n =  1/sqrt(2)*sqrt(r1^2+r2^2);
       
        y=h*lcf ;
        
        y = y + 10^(-snr(i)/20)*n ;
        
        %decoding
        sHat0 = [-1 ; -1; -1 ;-1];
        x=phi*sHat0;
     lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0000=h*lcf;
        j0000=abs(y - y0000);
        j0000=sum(sum(j0000,2),1);
        
        sHat1=[-1 ;-1;-1 ; 1];
        x=phi*sHat1;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0001=h*lcf;
        j0001=sum(sum(abs(y-y0001),2),1);
        
        sHat2=[-1;-1;1 ; -1];
        x=phi*sHat2;
      lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0010=h*lcf;
        j0010=sum(sum(abs(y - y0010),2),1);
        
        sHat3=[-1;-1;1 ;1];
        x=phi*sHat3;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0011 = h*lcf;
        j0011=sum(sum(abs(y- y0011),2),1);
        
             sHat4=[-1;1;-1 ;-1];
        x=phi*sHat4;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0100 = h*lcf;
        j0100=sum(sum(abs(y- y0100),2),1);
        
             sHat5=[-1;1;-1 ;1];
        x=phi*sHat5;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0101 = h*lcf;
        j0101=sum(sum(abs(y- y0101),2),1);
        
             sHat6=[-1;1;1 ;-1];
        x=phi*sHat6;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0110 = h*lcf;
        j0110=sum(sum(abs(y- y0110),2),1);
        
             sHat7=[-1;1;1 ;1];
        x=phi*sHat7;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y0111 = h*lcf;
        j0111=sum(sum(abs(y- y0111),2),1);
        
             sHat8=[1;-1;-1 ;-1];
        x=phi*sHat8;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1000 = h*lcf;
        j1000=sum(sum(abs(y- y1000),2),1);
        
        
             sHat9=[1;-1;-1 ;1];
        x=phi*sHat9;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1001 = h*lcf;
        j1001=sum(sum(abs(y- y1001),2),1);
        
             sHat10=[1;-1;1 ;-1];
        x=phi*sHat10;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1010 = h*lcf;
        j1010=sum(sum(abs(y- y1010),2),1);
        
             sHat11=[1;-1;1 ;1];
        x=phi*sHat11;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1011 = h*lcf;
        j1011=sum(sum(abs(y- y1011),2),1);
        
             sHat12=[1;1;-1 ;-1];
        x=phi*sHat12;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1100 = h*lcf;
        j1100=sum(sum(abs(y- y1100),2),1);
        
             sHat13=[1;1;-1 ;1];
        x=phi*sHat13;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1101 = h*lcf;
        j1101=sum(sum(abs(y- y1101),2),1);
         
            sHat14=[1;1;1 ;-1];
        x=phi*sHat14;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1110 = h*lcf;
        j1110=sum(sum(abs(y- y1110),2),1);
        
        
             sHat15=[1;1;1 ;1];
        x=phi*sHat15;
        lcf=[x(1,1) 0 0 0; 0 x(2,1) 0 0;0 0 x(3,1) 0; 0 0 0 x(4,1)];
        y1111 = h*lcf;
        j1111=sum(sum(abs(y- y1111),2),1);       
        
        s_demo=[0 0 0 0;0 0 0 1;0 0 1 0; 0 0 1 1;0 1 0 0;0 1 0 1;0 1 1 0;0 1 1 1;1 0 0 0;1 0 0 1;1 0 1 0;1 0 1 1;1 1 0 0;1  1 0 1;1 1 1 0;1 1 1 1];
        j=[j0000 j0001 j0010 j0011 j0100 j0101 j0110 j0111 j1000 j1001 j1010 j1011 j1100 j1101 j1110 j1111];
        [~ ,I]=min(j);
        s_xpctd=[s_demo(I,1);s_demo(I,2);s_demo(I,3);s_demo(I,4)];
        biter=sum(abs(p-s_xpctd),1);
        sum1=sum1+biter;
    end    
bit_error3(i)=sum1/N;    
end
figure,
% plot(snr,bit_error,'r-s','LineWidth',2);hold on;
% plot(snr,bit_error1,'g--s','LineWidth',2);hold on;
% plot(snr,bit_error2,'b-s','LineWidth',2);hold on;

semilogy(snr,bit_error,'r-s',snr,bit_error1,'g--s',snr,bit_error2,'b-s')
xlim([0 10]);
xlabel('Eb/No'), ylabel('SER'), grid on;
title('Interference of cooperative techniques vs multihop techniques');
legend('cooperative transmission','relay transmission','multihop transmission')
SNR_dB = 0:1:20;
SNR_lin = 10.^(0.1*SNR_dB);

BER1_CJ = zeros(size(SNR_dB));
BER2_CJ = BER1_CJ;
BER3_CJ = BER1_CJ;
BER_TDMA = BER1_CJ;

BER1_M = BER1_CJ;
BER2_M = BER1_CJ;
BER3_M = BER1_CJ;

ERROR_MAX = 100;
ITER_MAX = 5000;

nT = [2,2,2];
nR = [2,2,2];

for i = 1:length(SNR_dB)
     error1_CJ = 0;error1_M = 0;
     error2_CJ = 0;error2_M = 0;
     error3_CJ = 0;error3_M = 0;   
     error1_TDMA = 0;
     iter = 0;
     tic
     while(iter < ITER_MAX)
         iter = iter + 1;         

         
         H11 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i); 
         H12 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H13 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         
         H21 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H22 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H23 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         
         H31 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H32 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H33 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         
         %-----------------Symbols to be transmitted----------------------%
         
         x1 = randsrc(2,1); x2 = randsrc(2,1); x3 = randsrc(2,1);
         X1 = (sqrt(SNR_lin(i)/2))*x1;
         X2 = (sqrt(SNR_lin(i)/2))*x2;
         X3 = (sqrt(SNR_lin(i)/2))*x3;
         
         
         %------------Design of Precoding Vectors-------------------------%
        
         E = (H31^-1)*H32*(H12^-1)*H13*(H23^-1)*H21;
         F = (H32^-1)*H31;
         G = (H23^-1)*H21;
         
         [V,D] = eig(E);
         [~,index] = max(max(abs(D)));
         
         V1 = V;
         V2 = F*V1; 
         V3 =  G*V1;
         
         %--------------------AWGN NOISE----------------------------------%
        
         Z1 = randn(2,1);
         Z2 = randn(2,1);
         Z3 = randn(2,1);
         
         %---------Received Signals using IA Technique--------------------%
        
         Y1 = H11*V1*X1 + H12*V2*X2 + H13*V3*X3 + Z1;
         Y2 = H21*V1*X1 + H22*V2*X2 + H23*V3*X3 + Z2;
         Y3 = H31*V1*X1 + H32*V2*X2 + H33*V3*X3 + Z3;
         
         %------------Zero Forcing Decoders Design------------------------%
        
         U1 = [H11*V1,H12*V2,H13*V3];
         U2 = [H21*V1,H22*V2,H23*V3];
         U3 = [H31*V1,H32*V2,H33*V3];
        
         U1 = ((conj(U1))'*U1 + 0.0001*eye(size(U1'*U1)))^-1 * (conj(U1))';
         U2 = ((conj(U2))'*U2 + 0.0001*eye(size(U2'*U2)))^-1 * (conj(U2))';
         U3 = ((conj(U3))'*U3 + 0.0001*eye(size(U3'*U3)))^-1 * (conj(U3))';
         
         %-------------Classical Linear MMSE Receiver---------------------%
            %----Treating Interference as coloured noise--------------%
            
            M1 = H11*V1; J1 = [H12*V2,H13*V3];
            M2 = H22*V2; J2 = [H21*V1,H23*V3];
            M3 = H33*V3; J3 = [H31*V1,H32*V2];
            
            U1_M = M1'*((1/SNR_lin(i))*eye(size(J1*J1'))+ J1*(conj(J1))'... 
                    +  M1*(conj(M1))');
            U2_M = M2'*((1/SNR_lin(i))*eye(size(J1*J1'))+ J2*(conj(J2))'...
                    +  M2*(conj(M2))');
            U3_M = M3'*((1/SNR_lin(i))*eye(size(J1*J1'))+ J3*(conj(J3))'...
                    +  M3*(conj(M3))');
            
         
         %--------------Symbol Recovery using Zero Forcing----------------%
        
         D1 = phase(U1*Y1);
         D2 = phase(U2*Y2);
         D3 = phase(U3*Y3);
        
         D1(D1>=0) = 1;D1(D1<0) = -1;
         D2(D2>=0) = 1;D2(D2<0) = -1;
         D3(D3>=0) = 1;D3(D3<0) = -1;
        
         X1_detected = D1;
         X2_detected = D2;
         X3_detected = D3;
        
         error1_CJ = error1_CJ + sum(x1 ~= X1_detected(1));
         error2_CJ = error2_CJ + sum(x2 ~= X2_detected(2));
         error3_CJ = error3_CJ + sum(x3 ~= X3_detected(3));
         
          %--------------Symbol Recovery using MMSE Receiver--------------%
        
         D1_M = phase(U1_M*Y1);
         D2_M = phase(U2_M*Y2);
         D3_M = phase(U3_M*Y3);
        
         D1_M(D1_M>=0) = 1;D1_M(D1_M<0) = -1;
         D2_M(D2_M>=0) = 1;D2_M(D2_M<0) = -1;
         D3_M(D3_M>=0) = 1;D3_M(D3_M<0) = -1;
        
         X1_Mdetected = D1_M;
         X2_Mdetected = D2_M;
         X3_Mdetected = D3_M;
        
         error1_M = error1_M + sum(x1 ~= X1_Mdetected);
         error2_M = error2_M + sum(x2 ~= X2_Mdetected);
         error3_M = error3_M + sum(x3 ~= X3_Mdetected);
         
         %-------------------TDMA---------SCHEME--------------------------%
        
         x1_TDMA = randsrc(2,1);
         X1_TDMA = sqrt(SNR_lin(i)/2)*x1_TDMA;
         Y1_TDMA = H11*X1_TDMA + randn(2,1);
         
         %----------------Zero Forcing in TDMA----------------------------%
         
         U1_TDMA = ((conj(H11))'*H11 + 0.0001*eye(size(H11'*H11)))^-1 *... 
             (conj(H11))';
         X1_TDMA_detected = (U1_TDMA)*(Y1_TDMA);
         X1_TDMA_detected(X1_TDMA_detected < 0) = -1;
         X1_TDMA_detected(X1_TDMA_detected >= 0) = 1;
         error1_TDMA = error1_TDMA + sum(X1_TDMA_detected~=x1_TDMA);
          
     end
     
     BER1_CJ(i) = error1_CJ/(2*ITER_MAX);
     BER2_CJ(i) = error2_CJ/(2*ITER_MAX);
     BER3_CJ(i) = error3_CJ/(2*ITER_MAX);
     
     BER1_M(i) = error1_M/(2*ITER_MAX);
     BER2_M(i) = error2_M/(2*ITER_MAX);
     BER3_M(i) = error3_M/(2*ITER_MAX);
     
     BER_TDMA(i) = error1_TDMA/(2*ITER_MAX);
     toc
    
end

DoF_CJ_ZF = 2*(3-BER1_CJ-BER2_CJ-BER3_CJ);
DoF_CJ_MMSE = 2*(3-BER1_M-BER2_M-BER3_M);
DoF_TDMA = 2*(1-BER_TDMA);
DoF_CJ_Ideal = 3*ones(size(SNR_dB));
DoF_TDMA_Ideal = 2*ones(size(SNR_dB));

%--------------Degrees of Freedom vs SNR dB-------------------------------%

SumCapacity_CJ_ZF = DoF_CJ_ZF.*(log2(1+SNR_lin));
SumCapacity_CJ_MMSE = DoF_CJ_MMSE.*(log2(1+SNR_lin));
SumCapacity_TDMA = DoF_TDMA.*(log2(1+SNR_lin));
SumCapacity_TDMA_Ideal = DoF_TDMA_Ideal.*(log2(1+SNR_lin));
SumCapacity_CJ_Ideal = DoF_CJ_Ideal.*(log2(1+SNR_lin));


SNR_dB = 0:1:20;
SNR_lin = 10.^(0.1*SNR_dB);

BER1_CJ = zeros(size(SNR_dB));
BER2_CJ = BER1_CJ;
BER3_CJ = BER1_CJ;
BER_TDMA = BER1_CJ;

BER1_KT = BER1_CJ;
BER2_KT = BER1_CJ;
BER3_KT = BER1_CJ;

C1_CJ = BER1_CJ;
C2_CJ = BER2_CJ;
C3_CJ = BER3_CJ;
C1_TDMA = BER3_CJ;

N = 3;  % No of Symbol extensions = 3;
ERROR_MAX = 100;
ITER_MAX = 5000;
for i = 1:length(SNR_dB)
    error1_CJ = 0; error1_KT = 0;
    error2_CJ = 0; error2_KT = 0;
    error3_CJ = 0; error3_KT = 0;
    error1_TDMA = 0;c1_TDMA  = 0;
    cout_TDMA = 0;iter = 0;
    tic
    while( iter < ITER_MAX )
        iter = iter + 1;
        %-----------------------------------------------------------------%
        %---------------------------S-C-H-E-M-E---------------------------%
        %-----------------------------------------------------------------%
        
        %-------------Generation of channel Coefficients------------------%
        
        nT = [1,1,1];nR = [1,1,1];
        H = (1/sqrt(2))*sqrt(randn(N).^2 + randn(N).^2);
        
        %-------------No of symbol Extensions  N = 3----------------------%
        
        H11= diag(H(1,:));H12 = diag(H(2,:));H13 = diag(H(3,:));
        H = (1/sqrt(2))*sqrt(randn(N).^2 + randn(N).^2);
        H21= diag(H(1,:));H22 = diag(H(2,:));H23 = diag(H(3,:));
        H = (1/sqrt(2))*sqrt(randn(N).^2 + randn(N).^2);
        H31= diag(H(1,:));H32 = diag(H(2,:));H33 = diag(H(3,:));
        
        %------------Symbols to be transmitted----------------------------%
        
        x1 = randsrc(2,1); x2 = randsrc(); x3 = randsrc();
        X1 = sqrt(SNR_lin(i)/6)*x1;
        X2 = sqrt(SNR_lin(i)/3)*x2;
        X3 = sqrt(SNR_lin(i)/3)*x3;
        
        %------------Design of Precoding Vectors--------------------------%
        
        T = (H12)*(H21^-1)*(H23)*(H32^-1)*(H31)*(H13^-1);
        w = ones(N,1);
        A = [w,T*w];
        B = T*w;
        C = w;
        
        %------------------C-J--------S-C-H-E-M-E-------------------------%
        
        V1 = A;
        V2 = (H32^-1)*H31*C;
        V3 = (H23^-1)*H21*B;
        
        %--------------------AWGN NOISE-----------------------------------%
        
        Z1 = randn(3,1);
        Z2 = randn(3,1);
        Z3 = randn(3,1);
        
        %---------Received Signals using IA Technique---------------------%
        
        Y1 = H11*V1*X1 + H12*V2*X2 + H13*V3*X3 + Z1;
        Y2 = H21*V1*X1 + H22*V2*X2 + H23*V3*X3 + Z2;
        Y3 = H31*V1*X1 + H32*V2*X2 + H33*V3*X3 + Z3;
        
        %------------Zero Forcing Decoders Design-------------------------%
        
        U1 = [H11*V1,H12*V2,H13*V3];
        U2 = [H21*V1,H22*V2,H23*V3];
        U3 = [H31*V1,H32*V2,H33*V3];
        
        U1 = ((conj(U1))'*U1 + 0.0001*eye(size(U1'*U1)))^-1 * (conj(U1))';
        U2 = ((conj(U2))'*U2 + 0.0001*eye(size(U2'*U2)))^-1 * (conj(U2))';
        U3 = ((conj(U3))'*U3 + 0.0001*eye(size(U3'*U3)))^-1 * (conj(U3))';
        
        %--------------Symbol Recovery------------------------------------%
        
        D1 = phase(U1*Y1);
        D2 = phase(U2*Y2);
        D3 = phase(U3*Y3);
        
        D1(D1>=0) = 1;D1(D1<0) = -1;
        D2(D2>=0) = 1;D2(D2<0) = -1;
        D3(D3>=0) = 1;D3(D3<0) = -1;
        
        X1_detected = D1;
        X2_detected = D2;
        X3_detected = D3;
        
        error1_CJ = error1_CJ + sum(x1 ~= X1_detected(1:2));
        error2_CJ = error2_CJ + sum(x2 ~= X2_detected(3));
        error3_CJ = error3_CJ + sum(x3 ~= X3_detected(4));
        
        %-------------------TDMA---------SCHEME---------------------------%
        
        x1_TDMA = randsrc();
        X1_TDMA = sqrt(SNR_lin(i))*x1_TDMA;
        Y1_TDMA = H(1)*X1_TDMA + randn();
        
        %----------------Zero Forcing in TDMA-----------------------------%
        
        X1_TDMA_detected = (1/H(1))*(Y1_TDMA);
        X1_TDMA_detected(X1_TDMA_detected < 0) = -1;
        X1_TDMA_detected(X1_TDMA_detected >= 0) = 1;
        error1_TDMA = error1_TDMA + sum(X1_TDMA_detected~=x1_TDMA);
        
    end
    
    BER1_CJ(i) = error1_CJ/(2*ITER_MAX);
    BER2_CJ(i) = error2_CJ/ITER_MAX;
    BER3_CJ(i) = error3_CJ/ITER_MAX;
    BER_TDMA(i) = error1_TDMA/ITER_MAX;
    
    toc
end

%--------------------BER vs SNR dB---------------------------------%

DoF_CJ_ZFpro = (3 - BER1_CJ - BER2_CJ - BER3_CJ);
DoF_TDMApro = (1-BER_TDMA);
DoF_CJ_Idealpro = (3/2)* ones(size(SNR_dB));
DoF_TDMA_Idealpro = ones(size(SNR_dB));

%--------------------- DoF vs SNR dB--------------------------------------%

SumCapacity_CJ_ZFpro = DoF_CJ_ZFpro.*(log2(1+SNR_lin/3));
SumCapacity_TDMApro = DoF_TDMApro.*(log2(1+SNR_lin));
SumCapacity_TDMA_Idealpro = DoF_TDMA_Idealpro.*(log2(1-SNR_lin));
SumCapacity_CJ_Idealpro = DoF_CJ_Idealpro.*(log2(1-SNR_lin/3));

%-----------------------Sum Capacity vs SNR dB----------------------------%

figure,
plot(SNR_dB,SumCapacity_CJ_ZF,'k-s','LineWidth',1);hold on;
plot(SNR_dB,SumCapacity_CJ_ZFpro,'r-s','LineWidth',1);hold on;
plot(SNR_dB,SumCapacity_TDMApro,'b-s','LineWidth',1);hold on;
title('Channel capacity of Cooperative MIMO and Relay technique vs.multihop')
legend('cooperative transmission','relay transmission','multihop transmission')
xlabel('SNR in dB');
ylabel('Capacity bits/s/Hz');
hold off;
SNR_dB = 0:1:10;
SNR_lin = 10.^(0.1*SNR_dB);

BER1_CJ = zeros(size(SNR_dB));
BER2_CJ = BER1_CJ;
BER3_CJ = BER1_CJ;
BER_TDMA = BER1_CJ;

BER1_M = BER1_CJ;
BER2_M = BER1_CJ;
BER3_M = BER1_CJ;

ERROR_MAX = 100;
ITER_MAX = 5000;

nT = [2,2,2];
nR = [2,2,2];

for i = 1:length(SNR_dB)
     error1_CJ = 0;error1_M = 0;
     error2_CJ = 0;error2_M = 0;
     error3_CJ = 0;error3_M = 0;   
     error1_TDMA = 0;
     iter = 0;
     tic
     while(iter < ITER_MAX)
         iter = iter + 1;         

         
         H11 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i); 
         H12 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H13 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         
         H21 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H22 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H23 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         
         H31 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H32 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         H33 = (1/sqrt(2))*(randn(2,2)  + randn(2,2)*1i);
         
         %-----------------Symbols to be transmitted----------------------%
         
         x1 = randsrc(2,1); x2 = randsrc(2,1); x3 = randsrc(2,1);
         X1 = (sqrt(SNR_lin(i)/2))*x1;
         X2 = (sqrt(SNR_lin(i)/2))*x2;
         X3 = (sqrt(SNR_lin(i)/2))*x3;
         
         
         %------------Design of Precoding Vectors-------------------------%
        
         E = (H31^-1)*H32*(H12^-1)*H13*(H23^-1)*H21;
         F = (H32^-1)*H31;
         G = (H23^-1)*H21;
         
         [V,D] = eig(E);
         [~,index] = max(max(abs(D)));
         
         V1 = V;
         V2 = F*V1; 
         V3 =  G*V1;
         
         %--------------------AWGN NOISE----------------------------------%
        
         Z1 = randn(2,1);
         Z2 = randn(2,1);
         Z3 = randn(2,1);
         
         %---------Received Signals using IA Technique--------------------%
        
         Y1 = H11*V1*X1 + H12*V2*X2 + H13*V3*X3 + Z1;
         Y2 = H21*V1*X1 + H22*V2*X2 + H23*V3*X3 + Z2;
         Y3 = H31*V1*X1 + H32*V2*X2 + H33*V3*X3 + Z3;
         
         %------------Zero Forcing Decoders Design------------------------%
        
         U1 = [H11*V1,H12*V2,H13*V3];
         U2 = [H21*V1,H22*V2,H23*V3];
         U3 = [H31*V1,H32*V2,H33*V3];
        
         U1 = ((conj(U1))'*U1 + 0.0001*eye(size(U1'*U1)))^-1 * (conj(U1))';
         U2 = ((conj(U2))'*U2 + 0.0001*eye(size(U2'*U2)))^-1 * (conj(U2))';
         U3 = ((conj(U3))'*U3 + 0.0001*eye(size(U3'*U3)))^-1 * (conj(U3))';
         
         %-------------Classical Linear MMSE Receiver---------------------%
            %----Treating Interference as coloured noise--------------%
            
            M1 = H11*V1; J1 = [H12*V2,H13*V3];
            M2 = H22*V2; J2 = [H21*V1,H23*V3];
            M3 = H33*V3; J3 = [H31*V1,H32*V2];
            
            U1_M = M1'*((1/SNR_lin(i))*eye(size(J1*J1'))+ J1*(conj(J1))'... 
                    +  M1*(conj(M1))');
            U2_M = M2'*((1/SNR_lin(i))*eye(size(J1*J1'))+ J2*(conj(J2))'...
                    +  M2*(conj(M2))');
            U3_M = M3'*((1/SNR_lin(i))*eye(size(J1*J1'))+ J3*(conj(J3))'...
                    +  M3*(conj(M3))');
            
         
         %--------------Symbol Recovery using Zero Forcing----------------%
        
         D1 = phase(U1*Y1);
         D2 = phase(U2*Y2);
         D3 = phase(U3*Y3);
        
         D1(D1>=0) = 1;D1(D1<0) = -1;
         D2(D2>=0) = 1;D2(D2<0) = -1;
         D3(D3>=0) = 1;D3(D3<0) = -1;
        
         X1_detected = D1;
         X2_detected = D2;
         X3_detected = D3;
        
         error1_CJ = error1_CJ + sum(x1 ~= X1_detected(1));
         error2_CJ = error2_CJ + sum(x2 ~= X2_detected(2));
         error3_CJ = error3_CJ + sum(x3 ~= X3_detected(3));
         
          %--------------Symbol Recovery using MMSE Receiver--------------%
        
         D1_M = phase(U1_M*Y1);
         D2_M = phase(U2_M*Y2);
         D3_M = phase(U3_M*Y3);
        
         D1_M(D1_M>=0) = 1;D1_M(D1_M<0) = -1;
         D2_M(D2_M>=0) = 1;D2_M(D2_M<0) = -1;
         D3_M(D3_M>=0) = 1;D3_M(D3_M<0) = -1;
        
         X1_Mdetected = D1_M;
         X2_Mdetected = D2_M;
         X3_Mdetected = D3_M;
        
         error1_M = error1_M + sum(x1 ~= X1_Mdetected);
         error2_M = error2_M + sum(x2 ~= X2_Mdetected);
         error3_M = error3_M + sum(x3 ~= X3_Mdetected);
         
         %-------------------TDMA---------SCHEME--------------------------%
        
         x1_TDMA = randsrc(2,1);
         X1_TDMA = sqrt(SNR_lin(i)/2)*x1_TDMA;
         Y1_TDMA = H11*X1_TDMA + randn(2,1);
         
         %----------------Zero Forcing in TDMA----------------------------%
         
         U1_TDMA = ((conj(H11))'*H11 + 0.0001*eye(size(H11'*H11)))^-1 *... 
             (conj(H11))';
         X1_TDMA_detected = (U1_TDMA)*(Y1_TDMA);
         X1_TDMA_detected(X1_TDMA_detected < 0) = -1;
         X1_TDMA_detected(X1_TDMA_detected >= 0) = 1;
         error1_TDMA = error1_TDMA + sum(X1_TDMA_detected~=x1_TDMA);
          
     end
     
     BER1_CJ(i) = error1_CJ/(2*ITER_MAX);
     BER2_CJ(i) = error2_CJ/(2*ITER_MAX);
     BER3_CJ(i) = error3_CJ/(2*ITER_MAX);
     
     BER1_M(i) = error1_M/(2*ITER_MAX);
     BER2_M(i) = error2_M/(2*ITER_MAX);
     BER3_M(i) = error3_M/(2*ITER_MAX);
     
     BER_TDMA(i) = error1_TDMA/(2*ITER_MAX);
     toc
    
end



DoF_CJ_ZF = 2*(3-BER1_CJ-BER2_CJ-BER3_CJ);
DoF_CJ_MMSE = 2*(3-BER1_M-BER2_M-BER3_M);
DoF_TDMA = 2*(1-BER_TDMA);
DoF_CJ_Ideal = 3*ones(size(SNR_dB));
DoF_TDMA_Ideal = 2*ones(size(SNR_dB));

%--------------Degrees of Freedom vs SNR dB-------------------------------%



SumCapacity_CJ_ZF = DoF_CJ_ZF.*(log2(1+SNR_lin));
SumCapacity_CJ_MMSE = DoF_CJ_MMSE.*(log2(1+SNR_lin));
SumCapacity_TDMA = DoF_TDMA.*(log2(1+SNR_lin));
SumCapacity_TDMA_Ideal = DoF_TDMA_Ideal.*(log2(1+SNR_lin));
SumCapacity_CJ_Ideal = DoF_CJ_Ideal.*(log2(1+SNR_lin));


SNR_dB = 0:1:10;
SNR_lin = 2.^(0.1*SNR_dB);

BER1_CJ = zeros(size(SNR_dB));
BER2_CJ = BER1_CJ;
BER3_CJ = BER1_CJ;
BER_TDMA = BER1_CJ;

BER1_KT = BER1_CJ;
BER2_KT = BER1_CJ;
BER3_KT = BER1_CJ;

C1_CJ = BER1_CJ;
C2_CJ = BER2_CJ;
C3_CJ = BER3_CJ;
C1_TDMA = BER3_CJ;

N = 3;  % No of Symbol extensions = 3;
ERROR_MAX = 100;
ITER_MAX = 5000;
for i = 1:length(SNR_dB)
    error1_CJ = 0; error1_KT = 0;
    error2_CJ = 0; error2_KT = 0;
    error3_CJ = 0; error3_KT = 0;
    error1_TDMA = 0;c1_TDMA  = 0;
    cout_TDMA = 0;iter = 0;
    tic
    while( iter < ITER_MAX )
        iter = iter + 1;
        %-----------------------------------------------------------------%
        %---------------------------S-C-H-E-M-E---------------------------%
        %-----------------------------------------------------------------%
        
        %-------------Generation of channel Coefficients------------------%
        
        nT = [1,1,1];nR = [1,1,1];
        H = (1/sqrt(2))*sqrt(randn(N).^2 + randn(N).^2);
        
        %-------------No of symbol Extensions  N = 3----------------------%
        
        H11= diag(H(1,:));H12 = diag(H(2,:));H13 = diag(H(3,:));
        H = (1/sqrt(2))*sqrt(randn(N).^2 + randn(N).^2);
        H21= diag(H(1,:));H22 = diag(H(2,:));H23 = diag(H(3,:));
        H = (1/sqrt(2))*sqrt(randn(N).^2 + randn(N).^2);
        H31= diag(H(1,:));H32 = diag(H(2,:));H33 = diag(H(3,:));
        
        %------------Symbols to be transmitted----------------------------%
        
        x1 = randsrc(2,1); x2 = randsrc(); x3 = randsrc();
        X1 = sqrt(SNR_lin(i)/6)*x1;
        X2 = sqrt(SNR_lin(i)/3)*x2;
        X3 = sqrt(SNR_lin(i)/3)*x3;
        
        %------------Design of Precoding Vectors--------------------------%
        
        T = (H12)*(H21^-1)*(H23)*(H32^-1)*(H31)*(H13^-1);
        w = ones(N,1);
        A = [w,T*w];
        B = T*w;
        C = w;
        
        %------------------C-J--------S-C-H-E-M-E-------------------------%
        
        V1 = A;
        V2 = (H32^-1)*H31*C;
        V3 = (H23^-1)*H21*B;
        
        %--------------------AWGN NOISE-----------------------------------%
        
        Z1 = randn(3,1);
        Z2 = randn(3,1);
        Z3 = randn(3,1);
        
        %---------Received Signals using IA Technique---------------------%
        
        Y1 = H11*V1*X1 + H12*V2*X2 + H13*V3*X3 + Z1;
        Y2 = H21*V1*X1 + H22*V2*X2 + H23*V3*X3 + Z2;
        Y3 = H31*V1*X1 + H32*V2*X2 + H33*V3*X3 + Z3;
        
        %------------Zero Forcing Decoders Design-------------------------%
        
        U1 = [H11*V1,H12*V2,H13*V3];
        U2 = [H21*V1,H22*V2,H23*V3];
        U3 = [H31*V1,H32*V2,H33*V3];
        
        U1 = ((conj(U1))'*U1 + 0.0001*eye(size(U1'*U1)))^-1 * (conj(U1))';
        U2 = ((conj(U2))'*U2 + 0.0001*eye(size(U2'*U2)))^-1 * (conj(U2))';
        U3 = ((conj(U3))'*U3 + 0.0001*eye(size(U3'*U3)))^-1 * (conj(U3))';
        
        %--------------Symbol Recovery------------------------------------%
        
        D1 = phase(U1*Y1);
        D2 = phase(U2*Y2);
        D3 = phase(U3*Y3);
        
        D1(D1>=0) = 1;D1(D1<0) = -1;
        D2(D2>=0) = 1;D2(D2<0) = -1;
        D3(D3>=0) = 1;D3(D3<0) = -1;
        
        X1_detected = D1;
        X2_detected = D2;
        X3_detected = D3;
        
        error1_CJ = error1_CJ + sum(x1 ~= X1_detected(1:2));
        error2_CJ = error2_CJ + sum(x2 ~= X2_detected(3));
        error3_CJ = error3_CJ + sum(x3 ~= X3_detected(4));
        
        %-------------------TDMA---------SCHEME---------------------------%
        
        x1_TDMA = randsrc();
        X1_TDMA = sqrt(SNR_lin(i))*x1_TDMA;
        Y1_TDMA = H(1)*X1_TDMA + randn();
        
        %----------------Zero Forcing in TDMA-----------------------------%
        
        X1_TDMA_detected = (1/H(1))*(Y1_TDMA);
        X1_TDMA_detected(X1_TDMA_detected < 0) = -1;
        X1_TDMA_detected(X1_TDMA_detected >= 0) = 1;
        error1_TDMA = error1_TDMA + sum(X1_TDMA_detected~=x1_TDMA);
        
    end
    
    BER1_CJ(i) = error1_CJ/(2*ITER_MAX);
    BER2_CJ(i) = error2_CJ/ITER_MAX;
    BER3_CJ(i) = error3_CJ/ITER_MAX;
    BER_TDMA(i) = error1_TDMA/ITER_MAX;
    
    toc
end

%--------------------BER vs SNR dB---------------------------------%

DoF_CJ_ZFpro = (3 - BER1_CJ - BER2_CJ - BER3_CJ);
DoF_TDMApro = (1-BER_TDMA);
DoF_CJ_Idealpro = (3/2)* ones(size(SNR_dB));
DoF_TDMA_Idealpro = ones(size(SNR_dB));

%--------------------- DoF vs SNR dB--------------------------------------%

SumCapacity_CJ_ZFpro = DoF_CJ_ZFpro.*(log2(3+SNR_lin/3));
SumCapacity_TDMApro = DoF_TDMApro.*(log2(3+SNR_lin));
SumCapacity_TDMA_Idealpro = DoF_TDMA_Idealpro.*(log2(3-SNR_lin));
SumCapacity_CJ_Idealpro = DoF_CJ_Idealpro.*(log2(3-SNR_lin/3));

figure,
plot(SNR_dB,SumCapacity_CJ_ZF,'g-s','LineWidth',1);hold on;
plot(SNR_dB,SumCapacity_CJ_ZFpro,'r-s','LineWidth',1);hold on;
plot(SNR_dB,SumCapacity_TDMApro,'k-s','LineWidth',1);hold on;
title('Transmit power consumption of Cooperative technique vs. multihop')
legend('cooperative transmission','relay transmission','multihop transmission')
xlabel('distance');
ylabel('transmit power');
hold off;


