% 二つのグラフファイルを結合する関数
% 結合したグラフファイルがあるパスと結合後のグラフラベルを書き換える．

% hfig1 = open("C:\Users\TatsuyaIshiguro\Desktop\result_20220106\result_casadi\ipopt\goal swiching\juuretu 216\waypoint7,0\proposed\worst_time.fig");
% hfig2 = open("C:\Users\TatsuyaIshiguro\Desktop\result_20220106\result_casadi\ipopt\goal swiching\juuretu 216\waypoint7,0\farkas\worst_time.fig");
% hfig3 = open("C:\Users\TatsuyaIshiguro\Desktop\result_20220106\result_casadi\ipopt\goal swiching\juuretu 216\waypoint7,0\triangle\worst_time.fig");

hfig1 = open("C:\Users\TatsuyaIshiguro\Desktop\result_20220106\result_casadi\ipopt\goal swiching\juuretu 216\waypoint7,0\proposed\worst_time.fig");
hfig2 = open("C:\Users\TatsuyaIshiguro\Desktop\result_20220106\result_casadi\ipopt\goal swiching\juuretu 216\waypoint7,0\proposed_線分\worst_time.fig");

hfig3 = open("C:\Users\TatsuyaIshiguro\Desktop\result_20220106\result_casadi\ipopt\result_comparison_all\comparison_prop_conv\heiretu\start_point\start_point_ave_time_prop.fig");

ax1 = hfig1.Children;
x1 = ax1.Children.XData;
y1 = ax1.Children.YData;

ax2 = hfig2.Children;
x2 = ax2.Children.XData;
y2 = ax2.Children.YData;

% ax3 = hfig3.Children;
% x3 = ax3.Children.XData;
% y3 = ax3.Children.YData;

prop = mean(y1)
conv1 = mean(y2)
% conv2 = mean(y3)

figure(100)
set(0,'DefaultTextInterpreter','latex')

% g1 = repmat({'Proposed'},length(y1),1);
% g2 = repmat({'Conventional 1'},length(y2),1);
% g3 = repmat({'Conventional 2'},length(y3),1);

g1 = repmat("Rectacle",length(y1),1);
g2 = repmat("Line Segment",length(y2),1);

% boxplot([y1,y2,y3],[g1;g2;g3])
boxplot([y1,y2],[g1;g2])
hold on
% plot(x1,y1,'ko')
% hold on
% plot(x2,y2,'bo')
% hold on
% plot(x3,y3,'ro')
% hold on

% legend('proposed','conventional 1','conventional 2')
ylabel("worst-case CPU time [ms]")
grid on