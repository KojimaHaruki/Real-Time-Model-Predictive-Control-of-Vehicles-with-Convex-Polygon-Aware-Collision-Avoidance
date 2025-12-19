function x_est = kalmanFilterUpdate(y)
    % 状態推定関数: kalmanFilterUpdate
    % 入力: 
    %   y - 観測データ (3x1ベクトル)
    % 出力: 
    %   x_est - 推定された状態 (3x1ベクトル)

    % 状態と観測のサイズ
    stateSize = 3;
    measurementSize = 3;

    % 持続的な状態を保持するため、persistent変数を使用
    persistent x P F H Q R
    if isempty(x)
        % 初期状態
        x = [0.4;0.1;0.5];  % 初期状態ベクトル
        P = eye(stateSize);       % 初期誤差共分散行列

        % 状態遷移行列と観測行列（単位行列を仮定）
        F = eye(stateSize);       % 状態遷移行列 3x3
        H = eye(measurementSize); % 観測行列 3x3

        % プロセスノイズと観測ノイズの共分散行列
        Q = 0.1 * eye(stateSize);    % プロセスノイズ
        R = diag([1, 1, 10]);     % 観測ノイズ
    end

    % 予測ステップ
    x_pred = F * x;               % 状態の予測
    P_pred = F * P * F' + Q;      % 誤差共分散の予測

    % 更新ステップ
    K = P_pred * H' / (H * P_pred * H' + R);  % カルマンゲイン
    x = x_pred + K * (y - H * x_pred);        % 状態の更新
    P = (eye(stateSize) - K * H) * P_pred;    % 誤差共分散の更新

    % 出力
    x_est = x;
end



% function x_est = kalmanFilterUpdate(y)
%     % 状態推定関数: kalmanFilterUpdate
%     % 入力: 
%     %   y - 観測データ (3x1ベクトル)
%     % 出力: 
%     %   x_est - 推定された状態 (3x1ベクトル)
% 
%     % 持続的な状態を保持するため、persistent変数を使用
%     persistent kf;
% 
%     % trackingKFオブジェクトの初期化（最初の呼び出し時のみ実行）
%     if isempty(kf)
%         % 状態と観測のサイズ
%         stateSize = 3;
%         measurementSize = 3;
% 
%         % 状態遷移行列と観測行列（単位行列を仮定）
%         F = eye(stateSize);  % 状態遷移行列 3x3
%         H = eye(measurementSize);  % 観測行列 3x3
% 
%         % プロセスノイズと観測ノイズの共分散行列
%         Q = 0.01 * eye(stateSize);
%         R = diag([0.1, 0.1, 10]);
% 
%         % trackingKFオブジェクトの生成
%         kf = trackingKF('MotionModel', 'Custom', ...
%                         'StateTransitionModel', F, ...
%                         'MeasurementModel', H, ...
%                         'StateCovariance', eye(stateSize), ...
%                         'ProcessNoise', Q, ...
%                         'MeasurementNoise', R);
%     end
% 
%     % 予測ステップ（サンプリング時間は明示的に指定しない）
%     predict(kf);
% 
%     % 更新ステップ
%     x_est = correct(kf, y);
% end