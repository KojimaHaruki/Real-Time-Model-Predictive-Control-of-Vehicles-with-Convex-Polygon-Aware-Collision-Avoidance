% CSVファイルのパスを指定
file_path = ['Falcusbetahikakaku.csv'];

% CSVファイルを読み込む
data = readmatrix(file_path);

boxplot(data)
ylim([50 650]);