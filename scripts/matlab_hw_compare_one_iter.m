%% matlab_hw_compare_one_iter.m
% 与 dump_iter0_layers.py 对齐版本：
% 1) 固定 CODEWORD
% 2) layer/edge/shift 解析 rtl/decode_ctrl.v
% 3) 5bit 有符号饱和 [-16,15]
% 4) Min-Sum（无 offset）
% 5) 默认 1 轮
% 6) 输出格式与 Python dump 一致

clear; clc;

%% ===== 用户配置 =====
CTRL_PATH = fullfile('rtl', 'decode_ctrl.v');

CODEWORD_HEX = [ ...
    'F60305F50204F40405F40405F30304F30304F40405F40405F30304F20203' ...
    '57BF8E8D89D675A94E49741D9331C72CCDD33BF20DD2F350E98E355B9A3627' ...
    '6A1B0CB06FF24E6D063C0A61538B8BE6F4A34E088142446BD870E726AB23133' ...
    '40B77190F107F74EB5B8AC4AA20A00073463CD192ECCCB987C89B86BA54648D' ...
    'C052AFB0C1E557C5D328C2FE85BA3E14E64BC45302AF5CAC03CB143BE7B4FA86' ...
    ];

VERILOG_DUMP_PATH = ''; % 可选：用于 compare_trace

MAX_ITER = 8;
Z = 24;
W = 8;
CH_SAT_MAX = 15;      % 通道量化固定上限（5-bit）
CH_SAT_MIN = -16;     % 通道量化固定下限（5-bit）
INT_SAT_MAX = 127;    % 内部更新固定上限（8-bit）
INT_SAT_MIN = -128;   % 内部更新固定下限（8-bit）
NUM_LAYERS = 42;

awgn_env = getenv('USE_AWGN');
if isempty(awgn_env)
    USE_AWGN = true;      % 是否启用 AWGN 噪声（与 tb 一致的 BPSK+LLR 量化）
else
    USE_AWGN = any(strcmpi(strtrim(awgn_env), {'1','true','yes','on'}));
end
EBN0_DB = 8;            % Eb/N0 (dB)
CODE_RATE = 240.0/1248.0; % 码率
LLR_GAIN = 3.2;           % LLR 放大系数（与 tb 一致）
TB_CASE_NO = 1;                                   % 对齐 TB 的 CASE 编号
RNG_SEED_BASE = hex2dec('1A2B3C4D');             % 对齐 TB: 32'h1A2B3C4D
RNG_SEED_STEP = hex2dec('1001');                 % 对齐 TB: + case_no * 32'h1001
RNG_SEED = RNG_SEED_BASE + TB_CASE_NO*RNG_SEED_STEP;
USE_TB_NOISE_MODEL = true;                       % true: 12均匀和-6；false: randn

PRINT_EACH_EDGE = true;
VERILOG_VIEW_SHIFT = 12;
mode_env = getenv('SYNDROME_SHIFT_MODE');
if isempty(mode_env)
    SYNDROME_SHIFT_MODE = 'auto'; % 'auto'|'plus'|'minus'
else
    SYNDROME_SHIFT_MODE = mode_env;
end
PHASE_SHIFT_MODE = 'plus';    % phase1: llr/c2v 对齐方向（已验证最优）
BACK_SHIFT_MODE  = 'minus';   % phase2: l_new/r_new 回写方向（已验证最优）
AUTO_SCAN_4COMBO = true;      % 自动扫描 (++,+-,-+,--) 并给出最佳匹配
ITER_TRACE_REPORT = true;     % 输出每轮 word/bit/syndrome 轨迹
ALPHA_R_NEW = 1.00;           % R_new 缩放系数（1.0=标准Min-Sum）

RUN_NUMERIC_HARDNESS_COMPARE = true; % 数值硬度对比实验（通道固定5-bit，仅扫描/比较内部位宽）
SAT_SCAN_LIST = [16 24 32 40 48 56 64 80 96 112 128]; % 内部饱和幅度 |sat|，对应范围 [-N, N-1]
CMP_SAT_MAX = 127;            % 放宽量化上限（实验组）
CMP_SAT_MIN = -128;           % 放宽量化下限（实验组）
CMP_ALPHA   = 0.75;           % R_new 缩放（实验组）
alpha_cmp_env = getenv('RUN_ALPHA_COMPARE');
if isempty(alpha_cmp_env)
    RUN_ALPHA_COMPARE = false;    % 是否额外跑 alpha 对比组（默认关闭）
else
    RUN_ALPHA_COMPARE = any(strcmpi(strtrim(alpha_cmp_env), {'1','true','yes','on'}));
end

if strcmpi(SYNDROME_SHIFT_MODE, 'auto')
    fprintf('[Warn] SYNDROME_SHIFT_MODE=auto 仅用于诊断，不建议用于收敛判定。\n');
end
%% ====================

%% 1) CODEWORD -> 52个24bit word
codeword_hex = upper(strrep(CODEWORD_HEX, '_', ''));
assert(numel(codeword_hex) == 312, 'CODEWORD hex长度应为312，当前=%d', numel(codeword_hex));

cw_words_u32 = zeros(1, 52, 'uint32');
for i = 1:52
    h6 = codeword_hex((i-1)*6 + (1:6));
    cw_words_u32(i) = uint32(hex2dec(h6));
end

%% 2) 解析 decode_ctrl layer-edge 配置
assert(isfile(CTRL_PATH), '找不到文件: %s', CTRL_PATH);
ctrl_text = fileread(CTRL_PATH);

layer_edges = cell(1, NUM_LAYERS);
for lyr = 0:NUM_LAYERS-1
    p_body = ['16''d' num2str(lyr) ':\s*begin([\s\S]*?)\r?\n\s*end'];
    body_tok = regexp(ctrl_text, p_body, 'tokens', 'once');
    assert(~isempty(body_tok), 'decode_ctrl 中未找到 layer %d', lyr);
    body = body_tok{1};
    
    deg_tok = regexp(body, 'row_degree\s*(?:<=|=)\s*5''d(\d+)', 'tokens', 'once');
    assert(~isempty(deg_tok), 'layer %d 未找到 row_degree', lyr);
    deg = str2double(deg_tok{1});
    
    pairs = regexp(body, 'rom_col_idx_(\d)\s*(?:<=|=)\s*8''d(\d+)\s*;\s*rom_shift_\1\s*(?:<=|=)\s*8''d(\d+)', 'tokens');
    assert(~isempty(pairs), 'layer %d 未找到 col/shift 对', lyr);
    
    col = nan(1, deg);
    sh  = nan(1, deg);
    for t = 1:numel(pairs)
        idx = str2double(pairs{t}{1});
        if idx < deg
            col(idx+1) = str2double(pairs{t}{2});
            sh(idx+1)  = str2double(pairs{t}{3});
        end
    end
    assert(all(~isnan(col)) && all(~isnan(sh)), 'layer %d 的 edge 配置不完整', lyr);
    layer_edges{lyr+1} = [col(:), sh(:)];
end

base_addr = zeros(1, NUM_LAYERS);
acc = 0;
for lyr = 1:NUM_LAYERS
    base_addr(lyr) = acc;
    acc = acc + size(layer_edges{lyr}, 1);
end
C2V_DEPTH = acc;

fprintf('解析完成: NUM_LAYERS=%d, C2V_DEPTH=%d\n', NUM_LAYERS, C2V_DEPTH);

%% 3) syndrome 检查（支持 shift 正负方向自动判定）
[ok_syn, nz_cnt, syn_mode] = check_syndrome_hw(cw_words_u32, layer_edges, Z, SYNDROME_SHIFT_MODE);
if ok_syn
    fprintf('[Syndrome] PASS: H*c^T mod2 全0 (mode=%s)\n', syn_mode);
else
    fprintf('[Syndrome] FAIL: 非零校验数=%d (mode=%s)\n', nz_cnt, syn_mode);
end

%% 4) 初始化 llr_mem / c2v_mem
if USE_AWGN
    ebn0_lin = 10^(EBN0_DB/10);
    sigma2 = 1 / (2 * CODE_RATE * ebn0_lin);
    sigma = sqrt(sigma2);
    fprintf('[AWGN] Eb/N0=%.2f dB, sigma=%.6f, sigma2=%.6f, LLR_GAIN=%.2f\n', ...
        EBN0_DB, sigma, sigma2, LLR_GAIN);
else
    sigma2 = 0;
    sigma = 0;
end

llr_mem = build_llr_mem_initial(cw_words_u32, Z, USE_AWGN, sigma, sigma2, LLR_GAIN, CH_SAT_MIN, CH_SAT_MAX, RNG_SEED, USE_TB_NOISE_MODEL);
llr_mem_init = llr_mem;

c2v_mem = cell(1, C2V_DEPTH);
for a = 1:C2V_DEPTH
    c2v_mem{a} = zeros(1, Z, 'int16');
end

%% 5) 迭代译码（核心口径与 dump_iter0_layers.py 一致）
trace = struct;
trace.layers = cell(MAX_ITER, NUM_LAYERS);
iter_word_match = zeros(1, MAX_ITER);
iter_bit_match = zeros(1, MAX_ITER);
iter_plus_nz = zeros(1, MAX_ITER);
iter_minus_nz = zeros(1, MAX_ITER);
iter_nz_used = zeros(1, MAX_ITER);
iter_hash = zeros(1, MAX_ITER, 'uint32');

for itr = 1:MAX_ITER
    for lyr = 0:NUM_LAYERS-1
        edges = layer_edges{lyr+1};
        deg = size(edges,1);
        
        q_buf = zeros(deg, Z, 'int16');
        sign_buf = false(deg, Z);
        min1 = int16(ones(1,Z) * max(abs([INT_SAT_MIN, INT_SAT_MAX])));
        min2 = int16(ones(1,Z) * max(abs([INT_SAT_MIN, INT_SAT_MAX])));
        sign_all = false(1,Z);
        
        % phase1
        for e = 1:deg
            col = edges(e,1) + 1;
            sh  = edges(e,2);
            c2v_addr = base_addr(lyr+1) + e;
            
            llr_unp = llr_mem{col};
            c2v_unp = c2v_mem{c2v_addr};
            
            llr_shifted = apply_phase_shift(llr_unp, sh, Z, PHASE_SHIFT_MODE);
            c2v_shifted = apply_phase_shift(c2v_unp, sh, Z, PHASE_SHIFT_MODE);
            
            q = sat_vec(int16(llr_shifted - c2v_shifted), INT_SAT_MIN, INT_SAT_MAX);
            q_buf(e,:) = q;
            sign_buf(e,:) = (q < 0);
            
            sign_all = xor(sign_all, sign_buf(e,:));
            aq = abs(q);
            for j = 1:Z
                if aq(j) <= min1(j)
                    min2(j) = min1(j);
                    min1(j) = aq(j);
                elseif aq(j) < min2(j)
                    min2(j) = aq(j);
                end
            end
        end
        
        % phase2
        llr_hex_list = strings(1,deg);
        c2v_hex_list = strings(1,deg);
        
        if PRINT_EACH_EDGE
            fprintf('layer%d edges %s\n', lyr, char(edges_to_string(edges)));
        end
        
        for e = 1:deg
            col = edges(e,1) + 1;
            sh  = edges(e,2);
            c2v_addr = base_addr(lyr+1) + e;
            
            q = q_buf(e,:);
            sb = sign_buf(e,:);
            r_new = zeros(1,Z,'int16');
            l_new = zeros(1,Z,'int16');
            
            aq = abs(q);
            for j = 1:Z
                if aq(j) == min1(j)
                    use_min = min2(j);
                else
                    use_min = min1(j);
                end
                sgn = xor(sign_all(j), sb(j));
                if sgn
                    r = -int16(use_min);
                else
                    r = int16(use_min);
                end
                r = sat_scalar(r, INT_SAT_MIN, INT_SAT_MAX);
                r = scale_alpha(r, ALPHA_R_NEW, INT_SAT_MIN, INT_SAT_MAX);
                r_new(j) = r;
                l_new(j) = sat_scalar(int16(q(j) + r), INT_SAT_MIN, INT_SAT_MAX);
            end
            
            l_back = apply_phase_shift(l_new, sh, Z, BACK_SHIFT_MODE);
            r_back = apply_phase_shift(r_new, sh, Z, BACK_SHIFT_MODE);
            
            llr_mem{col} = l_back;
            c2v_mem{c2v_addr} = r_back;
            
            llr_hex_list(e) = vec_to_hex120(l_back, W);
            c2v_hex_list(e) = vec_to_hex120(r_back, W);
            
            if PRINT_EACH_EDGE
                hd_tb = hard_decision_word_tb_from_vec(l_back);
                llr_rv = circ_right_vec(l_back, VERILOG_VIEW_SHIFT, Z);
                hd_tb_rv = hard_decision_word_tb_from_vec(llr_rv);
                fprintf('  edge%d: col=%d sh=%d llr_out=0x%s c2v_out=0x%s hd_tb=0x%06X hd_tb_r%d=0x%06X\n', ...
                    e-1, col-1, sh, char(llr_hex_list(e)), char(c2v_hex_list(e)), hd_tb, VERILOG_VIEW_SHIFT, hd_tb_rv);
            end
        end
        
        rec.edges = edges;
        rec.llr_hex = llr_hex_list;
        rec.c2v_hex = c2v_hex_list;
        trace.layers{itr, lyr+1} = rec;
    end
    
    % 每轮迭代结束后都检查 syndrome，避免只看最终结果
    hd_iter = zeros(1,52,'uint32');
    for cc = 1:52
        hd_iter(cc) = hard_decision_word_from_vec(llr_mem{cc});
    end
    nz_plus_iter = syndrome_count(hd_iter, layer_edges, Z, +1);
    nz_minus_iter = syndrome_count(hd_iter, layer_edges, Z, -1);
    if strcmpi(SYNDROME_SHIFT_MODE, 'plus')
        mode_iter = 'plus';
        nz_iter = nz_plus_iter;
    elseif strcmpi(SYNDROME_SHIFT_MODE, 'minus')
        mode_iter = 'minus';
        nz_iter = nz_minus_iter;
    else
        if nz_minus_iter <= nz_plus_iter
            mode_iter = 'minus';
            nz_iter = nz_minus_iter;
        else
            mode_iter = 'plus';
            nz_iter = nz_plus_iter;
        end
    end
    ok_iter = (nz_iter == 0);
    
    [w_iter, b_iter, ~] = compare_words_bits(hd_iter, cw_words_u32, Z);
    iter_word_match(itr) = w_iter;
    iter_bit_match(itr) = b_iter;
    iter_plus_nz(itr) = nz_plus_iter;
    iter_minus_nz(itr) = nz_minus_iter;
    iter_nz_used(itr) = nz_iter;
    hash_acc = uint64(1469598103);
    for hh = 1:numel(hd_iter)
        hash_acc = bitxor(hash_acc, uint64(bitand(hd_iter(hh), uint32(hex2dec('FFFFFF')))) + uint64(hh)*uint64(2654435761));
        hash_acc = bitxor(bitshift(hash_acc, 5), bitshift(hash_acc, -2));
    end
    iter_hash(itr) = uint32(bitand(hash_acc, uint64(hex2dec('FFFFFFFF'))));
    
    if ITER_TRACE_REPORT
        fprintf('[Iter %2d] mode=%-5s nz=%3d pass=%d | plus=%3d minus=%3d | word=%2d/52 bit=%4d/1248 | hash=0x%08X\n', ...
            itr, mode_iter, nz_iter, ok_iter, nz_plus_iter, nz_minus_iter, w_iter, b_iter, iter_hash(itr));
    end
end

%% 6) 输出硬判前10个word
hd_words = zeros(1,52,'uint32');
for c = 1:52
    hd_words(c) = hard_decision_word_from_vec(llr_mem{c});
end

fprintf('\n[Hard Decision] first 10 words after iter=%d:\n', MAX_ITER);
for i = 1:10
    fprintf('word%02d = %06X\n', i-1, hd_words(i));
end

[same_word_cnt, same_bit_cnt, total_bit_cnt] = compare_words_bits(hd_words, cw_words_u32, Z);
fprintf('[Match] PHASE_SHIFT_MODE=%s BACK_SHIFT_MODE=%s, word_match=%d/%d, bit_match=%d/%d\n', ...
    PHASE_SHIFT_MODE, BACK_SHIFT_MODE, same_word_cnt, numel(hd_words), same_bit_cnt, total_bit_cnt);

fprintf('\n[Iter Summary]\n');
fprintf(' itr | word_match | bit_match | plus_nz | minus_nz | used_nz | hash\n');
for ii = 1:MAX_ITER
    fprintf(' %3d | %10d | %9d | %7d | %8d | %7d | 0x%08X\n', ...
        ii, iter_word_match(ii), iter_bit_match(ii), iter_plus_nz(ii), iter_minus_nz(ii), iter_nz_used(ii), iter_hash(ii));
end

first_ok_iter = find((iter_nz_used == 0) & (iter_bit_match == 1248), 1, 'first');
if isempty(first_ok_iter)
    fprintf('[Actual Iter Used] no full-pass in 1..%d (decoder ran all %d iters)\n', MAX_ITER, MAX_ITER);
else
    fprintf('[Actual Iter Used] first full-pass at iter=%d (decoder ran all %d iters in MATLAB model)\n', first_ok_iter, MAX_ITER);
end

period_list = [2 3 4 5];
fprintf('\n[Cycle Check]\n');
for pp = period_list
    if MAX_ITER > pp
        same_cnt = 0;
        for tt = pp+1:MAX_ITER
            if iter_hash(tt) == iter_hash(tt-pp)
                same_cnt = same_cnt + 1;
            end
        end
        fprintf(' period=%d => repeat_hits=%d/%d\n', pp, same_cnt, MAX_ITER-pp);
    end
end

if RUN_NUMERIC_HARDNESS_COMPARE
    fprintf('\n[Numeric Hardness Compare]\n');
    fprintf('  channel_sat=[%d,%d] (fixed)\n', CH_SAT_MIN, CH_SAT_MAX);
    cfg_names = {};
    cfg_sat_max = [];
    cfg_sat_min = [];
    cfg_alpha   = [];
    cfg_is_sat_scan = [];
    
    for ss = 1:numel(SAT_SCAN_LIST)
        sat_abs = SAT_SCAN_LIST(ss);
        cfg_names{end+1} = sprintf('sat_%d', sat_abs);
        cfg_sat_max(end+1) = sat_abs - 1;
        cfg_sat_min(end+1) = -sat_abs;
        cfg_alpha(end+1) = ALPHA_R_NEW;
        cfg_is_sat_scan(end+1) = 1;
    end
    
    if ~any(SAT_SCAN_LIST == (INT_SAT_MAX + 1))
        cfg_names{end+1} = 'int_fixed';
        cfg_sat_max(end+1) = INT_SAT_MAX;
        cfg_sat_min(end+1) = INT_SAT_MIN;
        cfg_alpha(end+1) = ALPHA_R_NEW;
        cfg_is_sat_scan(end+1) = 1;
    end
    
    if RUN_ALPHA_COMPARE
        cfg_names{end+1} = 'alpha_0p75';
        cfg_sat_max(end+1) = INT_SAT_MAX;
        cfg_sat_min(end+1) = INT_SAT_MIN;
        cfg_alpha(end+1) = CMP_ALPHA;
        cfg_is_sat_scan(end+1) = 0;
    end
    
    min_feasible_idx = 0;
    min_feasible_span = inf;
    
    for ci = 1:numel(cfg_names)
        cfg_word = zeros(1, MAX_ITER);
        cfg_bit  = zeros(1, MAX_ITER);
        cfg_nz   = zeros(1, MAX_ITER);
        
        for ii = 1:MAX_ITER
            hd_cfg = run_decode_once(layer_edges, base_addr, C2V_DEPTH, ...
                ii, Z, W, cfg_sat_min(ci), cfg_sat_max(ci), PHASE_SHIFT_MODE, BACK_SHIFT_MODE, false, VERILOG_VIEW_SHIFT, cfg_alpha(ci), ...
                build_llr_mem_initial(cw_words_u32, Z, USE_AWGN, sigma, sigma2, LLR_GAIN, CH_SAT_MIN, CH_SAT_MAX, RNG_SEED, USE_TB_NOISE_MODEL));
            
            [cfg_word(ii), cfg_bit(ii), ~] = compare_words_bits(hd_cfg, cw_words_u32, Z);
            nzp = syndrome_count(hd_cfg, layer_edges, Z, +1);
            nzm = syndrome_count(hd_cfg, layer_edges, Z, -1);
            
            if strcmpi(SYNDROME_SHIFT_MODE, 'plus')
                cfg_nz(ii) = nzp;
            elseif strcmpi(SYNDROME_SHIFT_MODE, 'minus')
                cfg_nz(ii) = nzm;
            else
                cfg_nz(ii) = min(nzp, nzm);
            end
        end
        
        pass_iters = find(cfg_nz == 0);
        [best_bit, best_itr] = max(cfg_bit);
        fprintf('  [%s] int_sat=[%d,%d], alpha=%.2f, pass_iters=%s, best_bit=%d@iter%d\n', ...
            cfg_names{ci}, cfg_sat_min(ci), cfg_sat_max(ci), cfg_alpha(ci), mat2str(pass_iters), best_bit, best_itr);
        
        fprintf('    [Iter Summary]\n');
        fprintf('     itr | bit_match | used_nz\n');
        for ii = 1:MAX_ITER
            fprintf('     %3d | %9d | %7d\n', ii, cfg_bit(ii), cfg_nz(ii));
        end
        
        is_feasible = all(cfg_nz == 0) && all(cfg_bit == 1248);
        if is_feasible && (cfg_is_sat_scan(ci) == 1)
            span = cfg_sat_max(ci) - cfg_sat_min(ci);
            if span < min_feasible_span
                min_feasible_span = span;
                min_feasible_idx = ci;
            end
        end
    end
    
    if min_feasible_idx ~= 0
        fprintf('  [Min Feasible Sat] %s => int_sat=[%d,%d], alpha=%.2f\n', ...
            cfg_names{min_feasible_idx}, cfg_sat_min(min_feasible_idx), cfg_sat_max(min_feasible_idx), cfg_alpha(min_feasible_idx));
    else
        fprintf('  [Min Feasible Sat] 未找到在 1..%d 轮内全通过的 sat 配置。\n', MAX_ITER);
    end
end

if AUTO_SCAN_4COMBO
    mode_list = {'plus','minus'};
    best_w = -1;
    best_b = -1;
    best_p = '';
    best_r = '';
    fprintf('\n[AutoScan] 4 mode combos:\n');
    for ip = 1:2
        for ir = 1:2
            p_mode = mode_list{ip};
            r_mode = mode_list{ir};
            hd_tmp = run_decode_once(layer_edges, base_addr, C2V_DEPTH, ...
                MAX_ITER, Z, W, INT_SAT_MIN, INT_SAT_MAX, p_mode, r_mode, false, VERILOG_VIEW_SHIFT, ALPHA_R_NEW, llr_mem_init);
            [w_cnt, b_cnt, t_cnt] = compare_words_bits(hd_tmp, cw_words_u32, Z);
            fprintf('  phase=%s back=%s => word_match=%d/%d, bit_match=%d/%d\n', ...
                p_mode, r_mode, w_cnt, numel(hd_tmp), b_cnt, t_cnt);
            if (b_cnt > best_b) || (b_cnt == best_b && w_cnt > best_w)
                best_b = b_cnt;
                best_w = w_cnt;
                best_p = p_mode;
                best_r = r_mode;
            end
        end
    end
    fprintf('[AutoScan Best] phase=%s back=%s => word_match=%d/52, bit_match=%d/1248\n', ...
        best_p, best_r, best_w, best_b);
end

%% 7) 可选 compare
if ~isempty(VERILOG_DUMP_PATH)
    assert(isfile(VERILOG_DUMP_PATH), '找不到 Verilog dump 文件: %s', VERILOG_DUMP_PATH);
    vdump = parse_verilog_dump(VERILOG_DUMP_PATH);
    compare_trace(trace, vdump, NUM_LAYERS);
end

fprintf('\n脚本结束。\n');

%% ======================== 本地函数 ========================
function v = build_llr_vec_from_word(word_u32, Z)
lanes = zeros(1, Z, 'int16');
for kk = 1:Z
    b = bitget(word_u32, kk); % kk=1 对应 bit0
    if b
        lanes(kk) = int16(-7);
    else
        lanes(kk) = int16(7);
    end
end
v = fliplr(lanes); % 对齐 Python unpack 口径
end

function v = build_llr_vec_from_word_awgn(word_u32, Z, sigma, sigma2, llr_gain, sat_min, sat_max, use_tb_noise_model)
lanes = zeros(1, Z, 'int16');
for kk = 1:Z
    b = bitget(word_u32, kk); % kk=1 对应 bit0
    if b
        x = -1.0;
    else
        x = 1.0;
    end
    if use_tb_noise_model
        noise_norm = sum(rand(1,12)) - 6.0;
        y = x + sigma * noise_norm;
    else
        y = x + sigma * randn();
    end
    llr_real = (2.0 * y / sigma2) * llr_gain;
    lanes(kk) = quantize_llr(llr_real, sat_min, sat_max);
end
v = fliplr(lanes); % 对齐 Python unpack 口径
end

function q = quantize_llr(llr_real, sat_min, sat_max)
if llr_real >= 0
    q_int = floor(llr_real + 0.5);
else
    q_int = ceil(llr_real - 0.5);
end
if q_int > sat_max
    q = int16(sat_max);
elseif q_int < sat_min
    q = int16(sat_min);
else
    q = int16(q_int);
end
end

function y = circ_left_vec(x, sh, Z)
y = zeros(size(x), 'like', x);
for jj = 1:Z
    idx = mod((jj-1) + sh, Z) + 1;
    y(jj) = x(idx);
end
end

function y = circ_right_vec(x, sh, Z)
y = zeros(size(x), 'like', x);
for jj = 1:Z
    idx = mod((jj-1) + Z - sh, Z) + 1;
    y(jj) = x(idx);
end
end

function y = sat_vec(x, mn, mx)
y = x;
y(y > mx) = mx;
y(y < mn) = mn;
end

function y = sat_scalar(x, mn, mx)
if x > mx
    y = int16(mx);
elseif x < mn
    y = int16(mn);
else
    y = int16(x);
end
end

function h = vec_to_hex120(v, W)
bits = repmat('0', 1, 24*W);
p = 1;
for kk = 1:24
    val = int32(v(kk));
    if val < 0
        u = val + 2^W;
    else
        u = val;
    end
    b = dec2bin(u, W);
    bits(p:p+W-1) = b;
    p = p + W;
end

hchars = repmat('0', 1, 30);
for ii = 1:30
    nib = bits((ii-1)*4 + (1:4));
    hchars(ii) = upper(dec2hex(bin2dec(nib),1));
end
h = string(hchars);
end

function w = hard_decision_word_from_vec(v)
lanes = fliplr(v);
w = uint32(0);
for kk = 1:24
    if lanes(kk) < 0
        w = bitor(w, bitshift(uint32(1), kk-1));
    end
end
end

function w = hard_decision_word_tb_from_vec(v)
Zloc = numel(v);
w = uint32(0);
for kk = 1:Zloc
    if v(kk) < 0
        w = bitor(w, bitshift(uint32(1), Zloc-kk));
    end
end
end

function s = edges_to_string(edges)
parts = cell(1, size(edges,1));
for ii = 1:size(edges,1)
    parts{ii} = sprintf('(%d, %d)', edges(ii,1), edges(ii,2));
end
s = ['[', strjoin(parts, ', '), ']'];
end

function [ok_syn, nz_cnt, used_mode] = check_syndrome_hw(cw_words_u32, layer_edges, Z, mode)
if nargin < 4 || isempty(mode)
    mode = 'auto';
end

plus_cnt = syndrome_count(cw_words_u32, layer_edges, Z, +1);
minus_cnt = syndrome_count(cw_words_u32, layer_edges, Z, -1);

switch lower(string(mode))
    case "plus"
        nz_cnt = plus_cnt;
        used_mode = 'plus';
    case "minus"
        nz_cnt = minus_cnt;
        used_mode = 'minus';
    otherwise
        if minus_cnt <= plus_cnt
            nz_cnt = minus_cnt;
            used_mode = 'minus';
        else
            nz_cnt = plus_cnt;
            used_mode = 'plus';
        end
end

fprintf('[Syndrome Debug] plus_nz=%d, minus_nz=%d\n', plus_cnt, minus_cnt);
ok_syn = (nz_cnt == 0);
end

function nz_cnt = syndrome_count(cw_words_u32, layer_edges, Z, sign_dir)
nz_cnt = 0;
for lyr = 1:numel(layer_edges)
    edges = layer_edges{lyr};
    for jj = 0:Z-1
        p = false;
        for ee = 1:size(edges,1)
            col = edges(ee,1) + 1;
            sh = edges(ee,2);
            if sign_dir > 0
                bit_idx = mod(jj + sh, Z);
            else
                bit_idx = mod(jj - sh, Z);
            end
            b = bitget(cw_words_u32(col), bit_idx+1);
            p = xor(p, logical(b));
        end
        if p
            nz_cnt = nz_cnt + 1;
        end
    end
end
end

function vdump = parse_verilog_dump(path)
txt = fileread(path);
lines = regexp(txt, '\r\n|\n|\r', 'split');

vdump = struct;
vdump.layers = containers.Map('KeyType','char','ValueType','any');

curLayer = -1;
for ii = 1:numel(lines)
    ln = strtrim(lines{ii});
    if isempty(ln)
        continue;
    end
    
    tL = regexp(ln, '^layer(\d+)\b', 'tokens', 'once');
    if ~isempty(tL)
        curLayer = str2double(tL{1});
        key = sprintf('L%d', curLayer);
        if ~isKey(vdump.layers, key)
            vdump.layers(key) = struct('llr', containers.Map('KeyType','double','ValueType','char'), ...
                'c2v', containers.Map('KeyType','double','ValueType','char'));
        end
        continue;
    end
    
    tE = regexp(ln, '^edge(\d+):.*llr_out=0x([0-9A-Fa-f]+).*c2v_out=0x([0-9A-Fa-f]+)', 'tokens', 'once');
    if ~isempty(tE) && curLayer >= 0
        ee = str2double(tE{1});
        llr = upper(tE{2});
        c2v = upper(tE{3});
        key = sprintf('L%d', curLayer);
        rec = vdump.layers(key);
        rec.llr(ee) = llr;
        rec.c2v(ee) = c2v;
        vdump.layers(key) = rec;
    end
end
end

function compare_trace(trace, vdump, NUM_LAYERS)
fprintf('\n===== Compare MATLAB vs Verilog Dump =====\n');
mismatch = 0;

itr = 1;
for lyr = 0:NUM_LAYERS-1
    key = sprintf('L%d', lyr);
    if ~isKey(vdump.layers, key)
        fprintf('Warning: dump缺少 %s\n', key);
        continue;
    end
    rec_v = vdump.layers(key);
    rec_m = trace.layers{itr, lyr+1};
    
    deg = numel(rec_m.llr_hex);
    for ee = 0:deg-1
        llr_m = char(rec_m.llr_hex(ee+1));
        c2v_m = char(rec_m.c2v_hex(ee+1));
        
        if isKey(rec_v.llr, ee)
            llr_v = rec_v.llr(ee);
        else
            llr_v = '';
        end
        if isKey(rec_v.c2v, ee)
            c2v_v = rec_v.c2v(ee);
        else
            c2v_v = '';
        end
        
        if ~strcmpi(llr_m, llr_v) || ~strcmpi(c2v_m, c2v_v)
            mismatch = mismatch + 1;
            fprintf('Mismatch @ layer%d edge%d:\n', lyr, ee);
            fprintf('  MATLAB : llr=0x%s c2v=0x%s\n', llr_m, c2v_m);
            fprintf('  Verilog: llr=0x%s c2v=0x%s\n', llr_v, c2v_v);
            if mismatch == 1
                fprintf('=> 首个偏差已定位在 layer%d edge%d\n', lyr, ee);
            end
        end
    end
end

if mismatch == 0
    fprintf('Compare PASS: 所有已提供 dump 的 layer/edge 一致。\n');
else
    fprintf('Compare FAIL: 总 mismatch = %d\n', mismatch);
end
end

function [same_word_cnt, same_bit_cnt, total_bit_cnt] = compare_words_bits(a_words, b_words, Z)
N = min(numel(a_words), numel(b_words));
same_word_cnt = 0;
same_bit_cnt = 0;
total_bit_cnt = N * Z;
mask = bitshift(uint32(1), Z) - 1;
for ii = 1:N
    a = bitand(uint32(a_words(ii)), mask);
    b = bitand(uint32(b_words(ii)), mask);
    if a == b
        same_word_cnt = same_word_cnt + 1;
    end
    x = bitxor(a, b);
    diff_cnt = 0;
    for kk = 1:Z
        diff_cnt = diff_cnt + bitget(x, kk);
    end
    same_bit_cnt = same_bit_cnt + (Z - diff_cnt);
end
end

function y = apply_phase_shift(x, sh, Z, mode)
if strcmpi(mode, 'minus')
    y = circ_right_vec(x, sh, Z);
else
    y = circ_left_vec(x, sh, Z);
end
end

function hd_words = run_decode_once(layer_edges, base_addr, C2V_DEPTH, ...
    MAX_ITER, Z, W, SAT_MIN, SAT_MAX, phase_mode, back_mode, print_each_edge, verilog_view_shift, alpha_r_new, llr_init)
llr_mem = llr_init;


c2v_mem = cell(1, C2V_DEPTH);
for a = 1:C2V_DEPTH
    c2v_mem{a} = zeros(1, Z, 'int16');
end

for itr = 1:MAX_ITER
    for lyr = 0:numel(layer_edges)-1
        edges = layer_edges{lyr+1};
        deg = size(edges,1);
        
        q_buf = zeros(deg, Z, 'int16');
        sign_buf = false(deg, Z);
        min1 = int16(ones(1,Z) * max(abs([SAT_MIN, SAT_MAX])));
        min2 = int16(ones(1,Z) * max(abs([SAT_MIN, SAT_MAX])));
        sign_all = false(1,Z);
        
        for e = 1:deg
            col = edges(e,1) + 1;
            sh  = edges(e,2);
            c2v_addr = base_addr(lyr+1) + e;
            
            llr_unp = llr_mem{col};
            c2v_unp = c2v_mem{c2v_addr};
            
            llr_shifted = apply_phase_shift(llr_unp, sh, Z, phase_mode);
            c2v_shifted = apply_phase_shift(c2v_unp, sh, Z, phase_mode);
            
            q = sat_vec(int16(llr_shifted - c2v_shifted), SAT_MIN, SAT_MAX);
            q_buf(e,:) = q;
            sign_buf(e,:) = (q < 0);
            
            sign_all = xor(sign_all, sign_buf(e,:));
            aq = abs(q);
            for j = 1:Z
                if aq(j) <= min1(j)
                    min2(j) = min1(j);
                    min1(j) = aq(j);
                elseif aq(j) < min2(j)
                    min2(j) = aq(j);
                end
            end
        end
        
        if print_each_edge
            fprintf('layer%d edges %s\n', lyr, char(edges_to_string(edges)));
        end
        
        for e = 1:deg
            col = edges(e,1) + 1;
            sh  = edges(e,2);
            c2v_addr = base_addr(lyr+1) + e;
            
            q = q_buf(e,:);
            sb = sign_buf(e,:);
            r_new = zeros(1,Z,'int16');
            l_new = zeros(1,Z,'int16');
            
            aq = abs(q);
            for j = 1:Z
                if aq(j) == min1(j)
                    use_min = min2(j);
                else
                    use_min = min1(j);
                end
                sgn = xor(sign_all(j), sb(j));
                if sgn
                    r = -int16(use_min);
                else
                    r = int16(use_min);
                end
                r = sat_scalar(r, SAT_MIN, SAT_MAX);
                r = scale_alpha(r, alpha_r_new, SAT_MIN, SAT_MAX);
                r_new(j) = r;
                l_new(j) = sat_scalar(int16(q(j) + r), SAT_MIN, SAT_MAX);
            end
            
            l_back = apply_phase_shift(l_new, sh, Z, back_mode);
            r_back = apply_phase_shift(r_new, sh, Z, back_mode);
            
            llr_mem{col} = l_back;
            c2v_mem{c2v_addr} = r_back;
            
            if print_each_edge
                llr_hex = vec_to_hex120(l_back, W);
                c2v_hex = vec_to_hex120(r_back, W);
                hd_tb = hard_decision_word_tb_from_vec(l_back);
                llr_rv = circ_right_vec(l_back, verilog_view_shift, Z);
                hd_tb_rv = hard_decision_word_tb_from_vec(llr_rv);
                fprintf('  edge%d: col=%d sh=%d llr_out=0x%s c2v_out=0x%s hd_tb=0x%06X hd_tb_r%d=0x%06X\n', ...
                    e-1, col-1, sh, char(llr_hex), char(c2v_hex), hd_tb, verilog_view_shift, hd_tb_rv);
            end
        end
    end
end

hd_words = zeros(1,52,'uint32');
for c = 1:52
    hd_words(c) = hard_decision_word_from_vec(llr_mem{c});
end
end

function y = scale_alpha(x, alpha, mn, mx)
if abs(alpha - 1.0) < 1e-12
    y = int16(x);
else
    y = sat_scalar(int16(round(double(x) * alpha)), mn, mx);
end
end

function llr_mem = build_llr_mem_initial(cw_words_u32, Z, use_awgn, sigma, sigma2, llr_gain, sat_min, sat_max, rng_seed, use_tb_noise_model)
if use_awgn
    rng(rng_seed);
end

llr_mem = cell(1,52);
for c = 1:52
    if use_awgn
        llr_mem{c} = build_llr_vec_from_word_awgn(cw_words_u32(c), Z, sigma, sigma2, llr_gain, sat_min, sat_max, use_tb_noise_model);
    else
        llr_mem{c} = build_llr_vec_from_word(cw_words_u32(c), Z);
    end
end
end
