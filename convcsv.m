% テキストファイルの読み込み
fileID = fopen('ipopt_log.txt', 'r');
fileContent = textscan(fileID, '%s', 'Delimiter', '\n');
fclose(fileID);

% CSVファイルに書き込むための新しいファイルを開く
csvFileID = fopen('output4.csv', 'w');

% 文字列を含む行を排除してCSVに変換
for i = 1:numel(fileContent{1})
    currentLine = fileContent{1}{i};
    try
        str2double(currentLine);
        isNumeric = true;
    catch
        isNumeric = false;
    end
    % 文字列を含まない場合のみ処理
    if isNumeric == true
        % カンマ区切りでCSVに書き込む
       fprintf(csvFileID, '%s\n', currentLine);
    end
end

% ファイルを閉じる (コメントアウトした場合は不要)
fclose(csvFileID);

disp('変換が完了しました。');