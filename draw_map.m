function draw_map(Map,ROW,COL)
% 绘制地图


for r=1:ROW
    for c=1:COL
        if Map(r,c)==1
            plot(c,r,'or');
        elseif Map(r,c)==2
            plot(c,r,'ob');
        end
    end
end
end