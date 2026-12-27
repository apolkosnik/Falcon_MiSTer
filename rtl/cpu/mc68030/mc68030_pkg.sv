// Motorola MC68030 + On-Die PMMU Microarchitecture & Datapath Contract Package.
// Reference: Motorola MC68030 Enhanced 32-Bit Microprocessor User's Manual (MC68030UM/AD)
// and M68000 Family Programmer's Reference Manual (M68000PM/AD).

/* verilator lint_off UNUSEDPARAM */
package mc68030_pkg;

	// CPU_MODEL parameter encodings
	localparam int MODEL_MC68020   = 0;
	localparam int MODEL_MC68EC030 = 1;
	localparam int MODEL_MC68030   = 2;

	// MicroROM & Entry Decode M10K dimensions
	localparam int UCODE_ADDR_W    = 11;
	localparam int UCODE_DEPTH     = (1 << UCODE_ADDR_W); // 2048 x 80b (16 M10Ks)
	localparam int DEC_ADDR_W      = 11;
	localparam int DEC_DEPTH       = (1 << DEC_ADDR_W);   // 2048 x 36b (8 M10Ks)

	// Well-known MicroROM fixed entry vectors
	localparam logic [10:0] UPC_RESET_ENTRY     = 11'h000;
	localparam logic [10:0] UPC_ILLEGAL_TRAP    = 11'h010;
	localparam logic [10:0] UPC_LINEA_TRAP      = 11'h018;
	localparam logic [10:0] UPC_LINEF_TRAP      = 11'h020;
	localparam logic [10:0] UPC_PRIV_TRAP       = 11'h028;
	localparam logic [10:0] UPC_TRACE_TRAP      = 11'h030;
	localparam logic [10:0] UPC_IRQ_ENTRY       = 11'h038;
	localparam logic [10:0] UPC_ADDR_ERR_ENTRY  = 11'h048;
	localparam logic [10:0] UPC_BUS_ERR_SHORT   = 11'h058; // Format $A (16 words)
	localparam logic [10:0] UPC_BUS_ERR_LONG    = 11'h070; // Format $B (46 words)
	localparam logic [10:0] UPC_PMMU_WALK_ENTRY = 11'h0A0; // Automatic ATC miss / M=0 table search
	localparam logic [10:0] UPC_MMU_CFG_TRAP    = 11'h0E0; // Vector 56 MMU Configuration

	// 32-entry x 32-bit MLAB Register File Slot Map
	typedef enum logic [4:0] {
		REG_D0     = 5'd0,
		REG_D1     = 5'd1,
		REG_D2     = 5'd2,
		REG_D3     = 5'd3,
		REG_D4     = 5'd4,
		REG_D5     = 5'd5,
		REG_D6     = 5'd6,
		REG_D7     = 5'd7,
		REG_A0     = 5'd8,
		REG_A1     = 5'd9,
		REG_A2     = 5'd10,
		REG_A3     = 5'd11,
		REG_A4     = 5'd12,
		REG_A5     = 5'd13,
		REG_A6     = 5'd14,
		REG_USP    = 5'd15, // Active A7 remaps 15 -> {USP(15), ISP(16), MSP(17)} via SR.{S,M}
		REG_ISP    = 5'd16,
		REG_MSP    = 5'd17,
		REG_TMP0   = 5'd18, // EU primary operand / EA value 0
		REG_TMP1   = 5'd19, // EU secondary / 64b high word
		REG_TMP2   = 5'd20, // EA1 effective address pointer
		REG_TMP3   = 5'd21, // EA2 effective address pointer
		REG_TMP4   = 5'd22, // Loop counter / MOVEM mask / BF offset-width
		REG_TMP5   = 5'd23, // Base save / frame scratch 0
		REG_TMP6   = 5'd24, // CIR dialog / frame scratch 1
		REG_TMP7   = 5'd25, // CAS2 / frame scratch 2
		REG_EA_PC  = 5'd26, // Instruction / extension PC snapshot
		REG_VEC_VA = 5'd27, // Vector offset / fault address scratch
		REG_MMU0   = 5'd28, // Reserved PMMU table-walk LA / state
		REG_MMU1   = 5'd29, // Reserved PMMU table-walk descriptor PA
		REG_MMU2   = 5'd30, // Reserved PMMU table-walk descriptor high word
		REG_MMU3   = 5'd31  // Reserved PMMU table-walk descriptor low word
	} reg_slot_t;

	// 6-bit Source / Destination Selector (bit 5 == 0 -> literal MLAB slot 0..31)
	typedef enum logic [5:0] {
		// Direct MLAB slots (bit 5 = 0; 6'd15 selects active A7 banked by SR.S/SR.M)
		SEL_D0          = 6'd0,
		SEL_D1          = 6'd1,
		SEL_D2          = 6'd2,
		SEL_D3          = 6'd3,
		SEL_D4          = 6'd4,
		SEL_D5          = 6'd5,
		SEL_D6          = 6'd6,
		SEL_D7          = 6'd7,
		SEL_A0          = 6'd8,
		SEL_A1          = 6'd9,
		SEL_A2          = 6'd10,
		SEL_A3          = 6'd11,
		SEL_A4          = 6'd12,
		SEL_A5          = 6'd13,
		SEL_A6          = 6'd14,
		SEL_A7_ACT      = 6'd15,
		SEL_ISP_SLOT    = 6'd16,
		SEL_MSP_SLOT    = 6'd17,
		SEL_TMP0        = 6'd18,
		SEL_TMP1        = 6'd19,
		SEL_TMP2        = 6'd20,
		SEL_TMP3        = 6'd21,
		SEL_TMP4        = 6'd22,
		SEL_TMP5        = 6'd23,
		SEL_TMP6        = 6'd24,
		SEL_TMP7        = 6'd25,
		SEL_EA_PC       = 6'd26,
		SEL_VEC_VA      = 6'd27,
		SEL_MMU0        = 6'd28,
		SEL_MMU1        = 6'd29,
		SEL_MMU2        = 6'd30,
		SEL_MMU3        = 6'd31,

		// Dynamic IR/EXT fields & architectural buses (bit 5 = 1)
		SEL_NONE        = 6'd32, // Zero on read; no writeback on d_dst
		SEL_IR_DN_2_0   = 6'd33, // D(IR[2:0])
		SEL_IR_AN_2_0   = 6'd34, // A(IR[2:0]) (active A7 when 7)
		SEL_IR_RN_3_0   = 6'd35, // R(IR[3:0]) (Dn if IR[3]==0 else An)
		SEL_IR_DN_11_9  = 6'd36, // D(IR[11:9])
		SEL_IR_AN_11_9  = 6'd37, // A(IR[11:9]) (active A7 when 7)
		SEL_EXT_RN_15_12= 6'd38, // R(EXT[15:12]) (MOVEC/MOVES/MUL.L/DIV.L/CHK2/index Xn)
		SEL_EXT_DN_14_12= 6'd39, // D(EXT[14:12])
		SEL_EXT_DN_2_0  = 6'd40, // D(EXT[2:0]) (CAS Dc / DIV Dr / BF Do)
		SEL_EXT_DN_8_6  = 6'd41, // D(EXT[8:6]) (CAS Du / BF Dw)
		SEL_MOVEM_RN    = 6'd42, // Current lowest/highest set register bit in MOVEM mask
		SEL_USP_RAW     = 6'd43, // Unbanked USP (slot 15)
		SEL_ISP_RAW     = 6'd44, // Unbanked ISP (slot 16)
		SEL_MSP_RAW     = 6'd45, // Unbanked MSP (slot 17)
		SEL_PC          = 6'd46, // Current instruction PC
		SEL_SR          = 6'd47, // 16-bit Status Register (zero-extended)
		SEL_CCR         = 6'd48, // 8-bit Condition Code Register
		SEL_VBR         = 6'd49, // Vector Base Register
		SEL_CACR        = 6'd50, // Cache Control Register
		SEL_CAAR        = 6'd51, // Cache Address Register
		SEL_SFC         = 6'd52, // Source Function Code [2:0]
		SEL_DFC         = 6'd53, // Destination Function Code [2:0]
		SEL_MDR         = 6'd54, // Memory Data Register (read latch / write out on d_dst)
		SEL_MDR_HI      = 6'd55, // Upper 32-bit MDR / EU res_hi
		SEL_MAR         = 6'd56, // Memory Address Register
		SEL_AU_OUT      = 6'd57, // Autonomous Address Unit output
		SEL_PMMU_DOUT   = 6'd58, // PMMU register / walk address output
		SEL_UIMM16_ZX   = 6'd59, // Microword imm16 zero-extended to 32b
		SEL_UIMM16_SX   = 6'd60, // Microword imm16 sign-extended to 32b
		SEL_PIPE_EXT_SX = 6'd61, // Pipe 16b/32b extension immediate
		SEL_IR_QUICK    = 6'd62, // ADDQ/SUBQ/shift 1..8 or MOVEQ sign-extended s8
		SEL_FAULT_INFO  = 6'd63  // Active fault address / SSW / stage B-C mux
	} reg_sel_t;

	// Operation Size (2 bits)
	typedef enum logic [1:0] {
		SZ_BYTE = 2'b00,
		SZ_WORD = 2'b01,
		SZ_LONG = 2'b10,
		SZ_DEC  = 2'b11  // Resolved dynamically from dec_entry.op_size
	} op_size_t;

	// Shared Execution Unit Opcode (6 bits)
	typedef enum logic [5:0] {
		EU_PASS_A     = 6'd0,
		EU_PASS_B     = 6'd1,
		EU_ADD        = 6'd2,
		EU_ADDX       = 6'd3,
		EU_SUB        = 6'd4,  // op_a - op_b
		EU_SUB_REV    = 6'd5,  // op_b - op_a
		EU_SUBX       = 6'd6,
		EU_CMP        = 6'd7,
		EU_NEG        = 6'd8,
		EU_NEGX       = 6'd9,
		EU_AND        = 6'd10,
		EU_OR         = 6'd11,
		EU_EOR        = 6'd12,
		EU_NOT        = 6'd13,
		EU_CLR        = 6'd14,
		EU_TST        = 6'd15,
		EU_EXT_W      = 6'd16, // Byte -> Word sign-extend
		EU_EXT_L      = 6'd17, // Word -> Long sign-extend
		EU_EXTB_L     = 6'd18, // Byte -> Long sign-extend (68020/030 EXTB.L)
		EU_SWAP       = 6'd19,
		EU_ABCD       = 6'd20,
		EU_SBCD       = 6'd21,
		EU_NBCD       = 6'd22,
		EU_PACK       = 6'd23,
		EU_UNPK       = 6'd24,
		EU_TAS        = 6'd25, // Test N/Z on byte and set bit 7
		EU_BSET       = 6'd26,
		EU_BCLR       = 6'd27,
		EU_BCHG       = 6'd28,
		EU_BTST       = 6'd29,
		EU_CHK        = 6'd30, // Signed 0 <= op_a <= op_b check
		EU_CHK2_LO    = 6'd31, // Step 1 of CHK2/CMP2 lower-bound compare
		EU_CHK2_HI    = 6'd32, // Step 2 of CHK2/CMP2 upper-bound compare
		EU_ASL        = 6'd33,
		EU_ASR        = 6'd34,
		EU_LSL        = 6'd35,
		EU_LSR        = 6'd36,
		EU_ROL        = 6'd37,
		EU_ROR        = 6'd38,
		EU_ROXL       = 6'd39,
		EU_ROXR       = 6'd40,
		EU_BFTST      = 6'd41,
		EU_BFEXTU     = 6'd42,
		EU_BFEXTS     = 6'd43,
		EU_BFCHG      = 6'd44,
		EU_BFCLR      = 6'd45,
		EU_BFSET      = 6'd46,
		EU_BFINS      = 6'd47,
		EU_BFFFO      = 6'd48,
		EU_PMMU_FIELD = 6'd49, // Variable TIx bitfield extract for PMMU table index
		EU_MUL_START  = 6'd50, // Kick radix-4 Booth multiplier (28 BCLK .W / 44 BCLK .L)
		EU_MUL_DONE   = 6'd51, // Read low 32b product (res_hi holds high 32b)
		EU_DIV_START  = 6'd52, // Kick non-restoring 64/32 divider
		EU_DIV_DONE   = 6'd53, // Read quotient (res_hi holds remainder)
		EU_RES_HI     = 6'd54, // Route stored res_hi (MUL Dh / DIV Dr / BF high byte) to res_lo
		EU_MASK_CLR_BIT = 6'd55 // Clear lowest/highest set bit in MOVEM mask
	} eu_op_t;

	// Condition Code Update Rule (4 bits)
	typedef enum logic [3:0] {
		CC_KEEP   = 4'd0,
		CC_LOGIC  = 4'd1,  // N, Z updated; V=0, C=0; X unchanged
		CC_ADD    = 4'd2,  // X=C, N, Z, V, C
		CC_SUB    = 4'd3,  // X=C, N, Z, V, C
		CC_CMP    = 4'd4,  // N, Z, V, C; X unchanged
		CC_ADDX   = 4'd5,  // X=C, N, Z=Z&z_cur, V, C
		CC_SUBX   = 4'd6,  // X=C, N, Z=Z&z_cur, V, C
		CC_BCD    = 4'd7,  // X=C, Z=Z&z_cur, C, undocumented N/V
		CC_SHIFT  = 4'd8,  // X(if cnt!=0 & !RO), N, Z, V, C
		CC_BIT    = 4'd9,  // Z = ~tested_bit; X, N, V, C unchanged
		CC_BF     = 4'd10, // N=msb_field, Z=(field==0), V=0, C=0; X unchanged
		CC_MUL    = 4'd11, // N, Z, V(64->32 ovf), C=0; X unchanged
		CC_DIV    = 4'd12, // N, Z, V(ovf -> V=1, N=1, Z=0), C=0; X unchanged
		CC_CHK    = 4'd13, // CHK N flag (<0 -> N=1, >upper -> N=0)
		CC_CHK2   = 4'd14  // CHK2/CMP2 Z=(eq_lo|eq_hi), C=out_of_bounds, silicon N/V
	} cc_mode_t;

	// Autonomous Address Unit & 3-Stage Instruction Pipe Command (4 bits)
	typedef enum logic [3:0] {
		AU_NOP          = 4'd0,
		AU_ADVANCE_IR   = 4'd1,  // Pop next primary opcode into Stage D
		AU_CONSUME_EXT16= 4'd2,  // Consume 16-bit extension word from Stage C
		AU_CONSUME_EXT32= 4'd3,  // Consume 32-bit extension longword from Stage C:B
		AU_POSTINC      = 4'd4,  // MAR <= base; au_out <= base + stride (min 2 on A7)
		AU_PREDEC       = 4'd5,  // MAR <= base - stride; au_out <= base - stride
		AU_DISP16       = 4'd6,  // MAR <= base + sext(ext16); consume ext16
		AU_PC_DISP16    = 4'd7,  // MAR <= ext_pc + sext(ext16); consume ext16
		AU_BRIEF_IDX    = 4'd8,  // MAR <= base + (Xn << scale) + sext(d8)
		AU_ADD_DISP     = 4'd9,  // MAR <= base + disp (full extension bd / od step)
		AU_ADD_INDEX    = 4'd10, // MAR <= base + (Xn << scale)
		AU_LOAD_MAR_A   = 4'd11, // MAR <= op_a
		AU_INC_MAR      = 4'd12, // MAR <= MAR + stride
		AU_DEC_MAR      = 4'd13, // MAR <= MAR - stride
		AU_LOAD_PC_A    = 4'd14  // Redirect PC & flush prefetch pipe to op_a
	} au_op_t;

	// Cache / BIU Memory Request Type (4 bits)
	typedef enum logic [3:0] {
		MEM_NOP           = 4'd0,
		MEM_RD_DATA       = 4'd1,  // Read data space (FC = {0, SR.S, 0}^1 -> 1 or 5)
		MEM_WR_DATA       = 4'd2,  // Write data space (FC = 1 or 5; postable to WPB)
		MEM_RD_PROG       = 4'd3,  // Read program space (PC-relative: FC = 2 or 6 when PCREL)
		MEM_RD_SUPV_DATA  = 4'd4,  // Explicit FC = 5 supervisor stack/vector read
		MEM_WR_SUPV_DATA  = 4'd5,  // Explicit FC = 5 supervisor stack frame write
		MEM_RD_SFC        = 4'd6,  // MOVES read using SFC[2:0]
		MEM_WR_DFC        = 4'd7,  // MOVES write using DFC[2:0]
		MEM_RMW_RD        = 4'd8,  // Locked RMC_n read (TAS / CAS / CAS2)
		MEM_RMW_WR        = 4'd9,  // Locked RMC_n write (completes or continues lock)
		MEM_RMW_REL       = 4'd10, // Release RMC_n without write (CAS mismatch)
		MEM_CIR_RD        = 4'd11, // FC = 7 CPU-space Coprocessor Interface read
		MEM_CIR_WR        = 4'd12, // FC = 7 CPU-space Coprocessor Interface write
		MEM_IACK          = 4'd13, // FC = 7 A[19:16]=4'hF Interrupt Acknowledge
		MEM_PMMU_RD       = 4'd14, // Physical-address PMMU descriptor read (bypasses ATC)
		MEM_PMMU_RMW_WR   = 4'd15  // Physical-address RMC_n descriptor U/M update + drain barrier
	} mem_op_t;

	// On-Die PMMU Control Operation (4 bits)
	typedef enum logic [3:0] {
		PMMU_NOP          = 4'd0,
		PMMU_REG_RD       = 4'd1,  // Read TC / SRP / CRP / TT0 / TT1 / MMUSR onto pmmu_dout
		PMMU_REG_WR       = 4'd2,  // Write TC / SRP / CRP / TT0 / TT1 / MMUSR (validates config)
		PMMU_PFLUSHA      = 4'd3,  // Flush all 22 ATC entries
		PMMU_PFLUSH_FC    = 4'd4,  // Flush ATC entries matching (FC & mask)
		PMMU_PFLUSH_FCEA  = 4'd5,  // Flush ATC entries matching (FC & mask) and LA page
		PMMU_PTEST0       = 4'd6,  // Level-0 ATC/TT probe -> updates MMUSR in 1 clock
		PMMU_WALK_INIT    = 4'd7,  // Latch faulted {LA, FC, RW, RMW} & emit root table/desc PA
		PMMU_WALK_STEP    = 4'd8,  // Inspect fetched descriptor, check limit/DT/S/WP, step TIx
		PMMU_ATC_LOAD     = 4'd9,  // Insert resolved translation into 22-entry CAM + MLAB ATC
		PMMU_PTEST_FIN    = 4'd10, // Finalize MMUSR (& A-reg descriptor PA) after PTEST 1..7 walk
		PMMU_PLOAD_INIT   = 4'd11  // Initialize walk for PLOADR / PLOADW using DFC/SFC & EA
	} pmmu_op_t;

	// Microsequencer Flow Control (3 bits)
	typedef enum logic [2:0] {
		SEQ_NEXT          = 3'd0, // If cond_true: target_upc; else: upc + 1
		SEQ_CALL          = 3'd1, // If cond_true: push (upc + 1) to uret stack, jump target_upc
		SEQ_RET           = 3'd2, // If cond_true: pop uret0 -> upc
		SEQ_DISPATCH_EXEC = 3'd3, // Jump to dec_entry.exec_uaddr
		SEQ_END_INST      = 3'd4, // Retire instruction; check Trace/LateFault/IRQ or dispatch next IR
		SEQ_TRAP          = 3'd5, // Raise internal exception (imm16[9:0] = vector byte offset)
		SEQ_FAULT_FRAME   = 3'd6, // Format $A/$B internal state pack/unpack helper step
		SEQ_SPECIAL       = 3'd7  // RESET pin pulse / STOP wait / Double-fault HALT (imm16[2:0])
	} seq_op_t;

	// Micro-Branch Condition Selector (5 bits)
	typedef enum logic [4:0] {
		COND_ALWAYS         = 5'd0,
		COND_NEVER          = 5'd1,
		COND_IR_CC          = 5'd2,  // Evaluates IR[11:8] (Bcc / Scc / DBcc / TRAPcc)
		COND_IR_CC_INV      = 5'd3,  // ~IR[11:8]
		COND_EU_Z           = 5'd4,  // EU result Z == 1
		COND_EU_NZ          = 5'd5,  // EU result Z == 0
		COND_EU_N           = 5'd6,  // EU result N == 1
		COND_EU_PL          = 5'd7,  // EU result N == 0
		COND_EU_C           = 5'd8,  // EU result C == 1
		COND_EU_NC          = 5'd9,  // EU result C == 0
		COND_EU_V           = 5'd10, // EU result V == 1
		COND_SR_S           = 5'd11, // SR.S == 1
		COND_SR_M           = 5'd12, // SR.M == 1
		COND_MOVEM_MORE     = 5'd13, // Mask register != 0
		COND_LOOP_NZ        = 5'd14, // Loop counter != 0
		COND_EXT_FULL       = 5'd15, // Extension word bit 8 == 1 (Full format vs Brief)
		COND_EA_IS_REG      = 5'd16, // EA mode is Dn or An (register direct)
		COND_DIV_ZERO       = 5'd17, // Divider detected zero divisor
		COND_CHK_TRAP       = 5'd18, // CHK / CHK2 out-of-bounds trap condition
		COND_MEM_AVEC       = 5'd19, // IACK terminated via AVEC_n
		COND_CIR_BUSY       = 5'd20, // CIR Response primitive == Null/Come-Again busy
		COND_CIR_EXC        = 5'd21, // CIR Response primitive requests pre/mid/post exception
		COND_PMMU_DONE      = 5'd22, // Table walk reached leaf / early termination
		COND_PMMU_FAULT     = 5'd23, // Table walk faulted (DT=0 / Limit / S / BERR)
		COND_PMMU_NEED_UM   = 5'd24, // Table walk needs U or M descriptor writeback
		COND_PMMU_LONG_DESC = 5'd25, // Current table/page descriptor is 8-byte Long format
		COND_BF_MEM_5B      = 5'd26, // Memory bitfield spans 5 bytes ((bit_off + width) > 32)
		COND_RTE_FMT_SHORT  = 5'd27, // Frame format == $0 or $1
		COND_RTE_FMT_LONG   = 5'd28, // Frame format == $A or $B
		COND_CIR_BIT        = 5'd29, // CIR response bit test (imm[1:0]: 0=DR, 1=TF, 2=DR|(rem==0), 3=PC)
		COND_CP_MORE        = 5'd30, // Coprocessor operand bytes remaining after chunk
		COND_CIR_AGAIN      = 5'd31  // Coprocessor service requires CIR_RESPONSE re-poll (CA=1 or T1 trace)
	} cond_sel_t;

	// Entry Decode M10K Entry (36 bits -> fits 2048 x 36b in 8 M10Ks)
	typedef struct packed {
		logic [10:0] ea_uaddr;     // [35:25] Shared EA calculation subroutine entry
		logic [10:0] exec_uaddr;   // [24:14] Opcode execution micro-routine entry
		op_size_t    op_size;      // [13:12] Decoded operand size (.B / .W / .L)
		logic        use_ea_sub;   // [11]    1 = call/run ea_uaddr before exec_uaddr
		logic        ea_read_val;  // [10]    1 = EA subroutine pre-fetches operand into TMP0
		logic        ea_is_rmw;    // [9]     1 = EA requires RMW permission check
		logic        priv_inst;    // [8]     1 = privileged instruction (traps to Vector 8 if !SR.S)
		logic        chg_of_flow;  // [7]     1 = eligible for T0 change-of-flow trace
		logic        is_illegal;   // [6]     1 = Vector 4 Illegal Instruction
		logic        is_linea;     // [5]     1 = Vector 10 Line 1010 Emulator
		logic        is_linef;     // [4]     1 = Vector 11 Line 1111 Emulator
		logic  [3:0] sub_mode;     // [3:0]   Opcode sub-variant hint (shift dir / Bcc / PMMU class)
	} dec_entry_t;

	// 80-bit Horizontal Microinstruction Word (2048 x 80b = 16 M10Ks)
	typedef struct packed {
		reg_sel_t    a_sel;        // [79:74] 6b Port A / EU op_a selector
		reg_sel_t    b_sel;        // [73:68] 6b Port B / EU op_b selector
		reg_sel_t    d_dst;        // [67:62] 6b Destination writeback selector
		op_size_t    op_size;      // [61:60] 2b SZ_BYTE / SZ_WORD / SZ_LONG / SZ_DEC
		eu_op_t      eu_op;        // [59:54] 6b Shared Execution Unit opcode
		cc_mode_t    cc_mode;      // [53:50] 4b CCR update rule
		au_op_t      au_op;        // [49:46] 4b Address Unit & Instruction Pipe op
		mem_op_t     mem_op;       // [45:42] 4b Cache / BIU request op
		pmmu_op_t    pmmu_op;      // [41:38] 4b On-die PMMU control op
		seq_op_t     seq_op;       // [37:35] 3b Microsequencer flow op
		cond_sel_t   cond_sel;     // [34:30] 5b Micro-branch condition selector
		logic [10:0] target_upc;   // [29:19] 11b Branch / Call target MicroROM address
		logic [15:0] imm16;        // [18:3]  16b Inline constant / vector / mask
		logic        wait_mem_eu;  // [2]     1b Stall microcycle until mem_op & EU MUL/DIV complete
		logic        latch_mdr;    // [1]     1b Capture dmem_rdata into MDR
		logic        priv_req;     // [0]     1b Require SR.S == 1
	} uword_t;

	// Differential Lockstep Retirement Bundle
	typedef struct packed {
		logic            valid;
		logic     [31:0] pc;
		logic     [15:0] ir;
		logic     [15:0] sr;
		logic [18*32-1:0] regs;    // {MSP, ISP, USP, A6..A0, D7..D0}
	} mc68030_retire_t;

endpackage
/* verilator lint_on UNUSEDPARAM */
