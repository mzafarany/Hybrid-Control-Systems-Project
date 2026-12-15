function chk
mdl='Furuta_phase3'; load_system(mdl);
ph=get_param([mdl '/Mux'],'PortHandles'); set_param(ph.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','xs');
pc=get_param([mdl '/Chart'],'PortHandles'); set_param(pc.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','md');
fid=fopen('chk.txt','w');
try
 out=sim(mdl,'StopTime','10','SignalLogging','on','SignalLoggingName','logsout'); L=out.logsout;
 x=L.get('xs').Values; m=L.get('md').Values;
 X=squeeze(x.Data); if size(X,1)==4, X=X'; end; M=squeeze(m.Data);
 ic=find(M==3,1);
 fprintf(fid,'capture %.2f s | final mode %d | th1_w %.3f deg | th0 %.1f deg | max|th0| %.0f | enters %d\n', m.Time(ic), M(end), X(end,2)*180/pi, X(end,1)*180/pi, max(abs(X(:,1)))*180/pi, sum(diff(M)~=0 & M(2:end)==3));
catch e, fprintf(fid,'ERR %s\n',e.message); end
fclose(fid);
set_param(ph.Outport(1),'DataLogging','off'); set_param(pc.Outport(1),'DataLogging','off');
end
