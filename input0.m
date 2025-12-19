%% iteration

% CSVを読み込む
csvData = readtable('output_kai4.csv'); % ファイル名は適切に変更してください

% テーブルに 'iter' という列が含まれていると仮定
% 'iter' が存在する列に対してのみ処理を行います。適宜修正してください。
if ismember('iter', csvData.Properties.VariableNames)
    % 値が0の直前の行の値のみを取得
    zero_indices = find(csvData.iter == 0);
    
    % 0より前の行を避けて値を取得
    values_before_zero = csvData.iter(max(1, zero_indices - 1));
    
    % NaNを削除
    values_before_zero = values_before_zero(~isnan(values_before_zero));
    
    % 空でない場合はCSVファイルに保存
    if ~isempty(values_before_zero)
        output_table = table(values_before_zero, 'VariableNames', {'Var1'});
        writetable(output_table, 'output00.csv');
        disp('CSVファイルに保存しました。');
    else
        disp('値が0の直前の行が見つかりませんでした。CSVファイルは作成されませんでした。');
    end
else
    disp('テーブルに ''iter'' 列が存在しません。処理を中止します。');
end
figure(1)
% CSVファイルからデータを読み取る
csvData = readtable('output00.csv'); % ファイル名は適切に変更してください
rows = 3:height(csvData);
% プロットする列のデータ
 % 適切な列名に変更
x = (rows-2)*0.2;
y = csvData.Var1(3:height(csvData),1); % 適切な列名に変更

% プロット
plot(x, y, 'o-'); % 'o-'は点と線でプロットする例
ylim([0,120])
% グラフにタイトルやラベルを追加するなど、必要に応じてカスタマイズ

xlabel('simulationtime');
ylabel('iteration');

% グリッドを表示
grid on;

%% ls
% CSVを読み込む
csvData = readtable('output_kai4.csv'); % ファイル名は適切に変更してください
% csvData を使用するように修正
if ismember('ls', csvData.Properties.VariableNames)
    % 'ls' 列の値を合計する
    total = 0;

    % 合計した値を格納する配列
    sum_values = [];

    % テーブルの行数
    num_rows = height(csvData);

    % 行ごとに値を合計し、0が出るまで続ける
    for i = 1:num_rows
        total = total + csvData.ls(i);

        % 0が出たら合計値を配列に追加して、合計をリセット
        if csvData.ls(i) == 0
            sum_values = [sum_values, total];
            total = 0;
        end
    end

    % 最後のセグメントの合計を追加
    sum_values = [sum_values, total];

    % 合計値をCSVファイルに保存
    writematrix(sum_values', 'outputls.csv');
    disp('CSVファイルに合計値を保存しました。');
else
    disp('テーブルに ''ls'' 列が存在しません。処理を中止します。');
end
% CSVファイルからデータを読み取る
figure(2)
csvData = readtable('outputls.csv'); % ファイル名は適切に変更してください
rows = 3:height(csvData);
% プロットする列のデータ
 % 適切な列名に変更
x = (rows-2)*0.2;
y = csvData.Var1(3:height(csvData),1); % 適切な列名に変更

% プロット
plot(x, y, 'o-'); % 'o-'は点と線でプロットする例
ylim([0,120])

% グラフにタイトルやラベルを追加するなど、必要に応じてカスタマイズ

xlabel('simulationtime');
ylabel('ls');

% グリッドを表示
grid on;