import re
from pathlib import Path

# ===== config =====
LAYER_START = 0
LAYER_END = 41  # inclusive
DUMP_LLR = True
DUMP_C2V = True
DUMP_HD = True
VERILOG_VIEW_SHIFT = 12
# ==================

tb_path = Path("sim/tb_ldpc_decoder_simple.v")
ctrl_path = Path("rtl/decode_ctrl.v")

text = tb_path.read_text(encoding="utf-8", errors="ignore")
m = re.search(r"CODEWORD\s*=\s*\n\s*1248'h([0-9A-Fa-f_]+)", text)
codeword = int(m.group(1).replace("_", ""), 16)

ctrl = ctrl_path.read_text(encoding="utf-8", errors="ignore")

def get_layer(layer_idx):
    body = re.search(rf"16'd{layer_idx}:\s*begin\s*(.*?)\n\s*end", ctrl, re.S).group(1)
    degree = int(re.search(r"row_degree\s*<=\s*5'd(\d+)", body).group(1))
    cols = {}
    shifts = {}
    for m2 in re.finditer(r"rom_col_idx_(\d)\s*<=\s*8'd(\d+)\s*;\s*rom_shift_\1\s*<=\s*8'd(\d+)", body):
        idx = int(m2.group(1))
        cols[idx] = int(m2.group(2))
        shifts[idx] = int(m2.group(3))
    return [(cols[i], shifts[i]) for i in range(degree)]

Z=24
W=5
SAT_MAX=15
SAT_MIN=-16

def build_llr_word(bits24):
    llr_bus = 0
    for k in range(Z):
        bit = (bits24 >> k) & 1
        llr_val = -7 if bit else 7
        llr_bus |= (llr_val & ((1<<W)-1)) << (k*W)
    return llr_bus

def unpack_vec(llr_bus):
    arr = []
    for k in range(Z):
        msb = (Z - k) * W - 1
        lsb = msb - (W-1)
        v = (llr_bus >> lsb) & ((1<<W)-1)
        if v & (1<<(W-1)):
            v = v - (1<<W)
        arr.append(v)
    return arr

def pack_vec(arr):
    out = 0
    for k in range(Z):
        v = arr[k] & ((1<<W)-1)
        msb = (Z - k) * W - 1
        lsb = msb - (W-1)
        out |= v << lsb
    return out

def sat(val):
    if val > SAT_MAX: return SAT_MAX
    if val < SAT_MIN: return SAT_MIN
    return val

def rotate_lanes_right_bus(llr_bus, shift):
    arr = unpack_vec(llr_bus)
    s = shift % Z
    arr_rot = [arr[(k - s) % Z] for k in range(Z)]
    return pack_vec(arr_rot)

def hard_decision_word_tb(llr_bus):
    arr = unpack_vec(llr_bus)
    out = 0
    for k in range(Z):
        bit = 1 if arr[k] < 0 else 0
        out |= bit << (Z - 1 - k)
    return out

# initial LLR RAM from codeword
words = []
for i in range(52):
    shift = 24*(52-1-i)
    words.append((codeword >> shift) & ((1<<24)-1))
llr_mem = [build_llr_word(w) for w in words]

# C2V RAM
C2V_DEPTH = 197
c2v_mem = [0]*C2V_DEPTH

# base addr per layer
layer_edges = [get_layer(i) for i in range(42)]
base_addr = []
acc = 0
for edges in layer_edges:
    base_addr.append(acc)
    acc += len(edges)

def run_layer(layer_idx):
    edges = layer_edges[layer_idx]
    q_buf = []
    sign_buf = []
    min1 = [ (1<<W)-1 ]*Z
    min2 = [ (1<<W)-1 ]*Z
    sign_all = [0]*Z

    # phase1
    for edge_idx,(col,sh) in enumerate(edges):
        llr_in = llr_mem[col]
        c2v_in = c2v_mem[base_addr[layer_idx] + edge_idx]
        llr_unp = unpack_vec(llr_in)
        c2v_unp = unpack_vec(c2v_in)
        llr_shifted = [llr_unp[(j+sh)%Z] for j in range(Z)]
        c2v_shifted = [c2v_unp[(j+sh)%Z] for j in range(Z)]
        q = [sat(llr_shifted[j]-c2v_shifted[j]) for j in range(Z)]
        q_buf.append(q)
        sign_buf.append([1 if q[j]<0 else 0 for j in range(Z)])
        for j in range(Z):
            sign_all[j] ^= 1 if q[j]<0 else 0
            aq = abs(q[j])
            if aq <= min1[j]:
                min2[j] = min1[j]
                min1[j] = aq
            elif aq < min2[j]:
                min2[j] = aq

    # phase2
    llr_out_list = []
    c2v_out_list = []
    for edge_idx,(col,sh) in enumerate(edges):
        q = q_buf[edge_idx]
        sb = sign_buf[edge_idx]
        r_new = [0]*Z
        l_new = [0]*Z
        for j in range(Z):
            use_min = min2[j] if abs(q[j]) == min1[j] else min1[j]
            sign = sign_all[j] ^ sb[j]
            r = -use_min if sign else use_min
            r = sat(r)
            r_new[j] = r
            l_new[j] = sat(q[j] + r)

        l_back = [0]*Z
        r_back = [0]*Z
        for j in range(Z):
            idx = (j + Z - sh) % Z
            l_back[idx] = l_new[j]
            r_back[idx] = r_new[j]

        llr_out = pack_vec(l_back)
        c2v_out = pack_vec(r_back)

        llr_out_list.append(llr_out)
        c2v_out_list.append(c2v_out)

        llr_mem[col] = llr_out
        c2v_mem[base_addr[layer_idx] + edge_idx] = c2v_out

    return edges, llr_out_list, c2v_out_list

for layer in range(LAYER_START, LAYER_END+1):
    edges, llr_list, c2v_list = run_layer(layer)
    print(f"layer{layer} edges {edges}")
    for i in range(len(edges)):
        col, sh = edges[i]
        parts = []
        parts.append(f"col={col} sh={sh}")
        if DUMP_LLR:
            parts.append(f"llr_out=0x{llr_list[i]:030X}")
        if DUMP_C2V:
            parts.append(f"c2v_out=0x{c2v_list[i]:030X}")
        if DUMP_HD:
            hd_tb = hard_decision_word_tb(llr_list[i])
            llr_r12 = rotate_lanes_right_bus(llr_list[i], VERILOG_VIEW_SHIFT)
            hd_tb_r12 = hard_decision_word_tb(llr_r12)
            parts.append(f"hd_tb=0x{hd_tb:06X}")
            parts.append(f"hd_tb_r{VERILOG_VIEW_SHIFT}=0x{hd_tb_r12:06X}")
        print(f"  edge{i}: " + " ".join(parts))