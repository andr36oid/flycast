#include "ta.h"
#include "ta_ctx.h"
#include "hw/holly/holly_intc.h"
#include "pvr_mem.h"
#ifdef FLYCAST_A35_TA_WORKER
#include "cfg/option.h"
#include "ta_submission_queue.h"
#include <android/log.h>
#include <memory>
#endif

/*
	Threaded TA Implementation

	Main thread -> ta data -> stored	(tactx)

	Render/TA thread -> ta data -> draw lists -> draw
*/

#if HOST_CPU == CPU_X86
#include <xmmintrin.h>
struct simd256_t
{
	alignas(32) __m128 data[2];
};
#elif HOST_CPU == CPU_ARM && defined(__ARM_NEON__)
#include <arm_neon.h>
struct simd256_t
{
	alignas(32) uint64x2_t data[2];
};
#else
struct simd256_t
{
	alignas(32) u64 data[4];
};
#endif

/*
	Partial TA parsing for in emu-side handling. Properly tracks 32/64 byte state, and
	Calls a helper function every time something important (SOL/EOL, etc) happens

	Uses a state machine, with 3 bits state and 8 bits (PT:OBJ[6:2]) input
*/

enum ta_state
{
	               // -> TAS_NS, TAS_PLV32, TAS_PLHV32, TAS_PLV64, TAS_PLHV64, TAS_MLV64
	TAS_NS,        //

	               // -> TAS_NS, TAS_PLV32, TAS_PLHV32, TAS_PLV64, TAS_PLHV64
	TAS_PLV32,     //polygon list PMV<?>, V32
	
	               // -> TAS_NS, TAS_PLV32, TAS_PLHV32, TAS_PLV64, TAS_PLHV64
	TAS_PLV64,     //polygon list PMV<?>, V64

	               // -> TAS_NS, TAS_MLV64, TAS_MLV64_H
	TAS_MLV64,     //mv list

	               // -> TAS_PLV32
	TAS_PLHV32,    //polygon list PMV<64> 2nd half -> V32

	               // -> TAS_PLV64
	TAS_PLHV64,    //polygon list PMV<64> 2nd half -> V64

	               // -> TAS_PLV64_H
	TAS_PLV64_H,   //polygon list V64 2nd half


	               // -> TAS_MLV64
	TAS_MLV64_H,   //mv list, 64 bit half
};

/* state | PTEOS | OBJ -> next, proc*/

#define ta_cur_state  (ta_fsm[2048])

u8 ta_fsm[2049];	//[2048] stores the current state
u32 ta_fsm_cl=7;

u32 taRenderPass;

static void fill_fsm(ta_state st, s8 pt, s8 obj, ta_state next, u32 proc=0, u32 sz64=0)
{
	for (int i=0;i<8;i++)
	{
		if (pt != -1) i=pt;

		for (int j=0;j<32;j++)
		{
			if (obj != -1) j=obj;
			verify(ta_fsm[(st<<8)+(i<<5)+j]==(0x80+st));
			ta_fsm[(st<<8)+(i<<5)+j]=next | proc*16 /*| sz64*32*/;
			if (obj != -1) break;
		}

		if (pt != -1) break;
	}
}

static void fill_fsm()
{
	//initialise to invalid
	for (int i=0;i<2048;i++)
		ta_fsm[i]=(i>>8) | 0x80;


	for (int i=0;i<8;i++)
	{
		switch(i)
		{
		case ParamType_End_Of_List:
			{
				//End of list -> process it !
				fill_fsm(TAS_NS,ParamType_End_Of_List,-1,TAS_NS,1);
				fill_fsm(TAS_PLV32,ParamType_End_Of_List,-1,TAS_NS,1);
				fill_fsm(TAS_PLV64,ParamType_End_Of_List,-1,TAS_NS,1);
				fill_fsm(TAS_MLV64,ParamType_End_Of_List,-1,TAS_NS,1);
			}
			break;

		case ParamType_User_Tile_Clip:
		case ParamType_Object_List_Set:
			{
				//32B commands, no state change
				fill_fsm(TAS_NS,i,-1,TAS_NS);
				fill_fsm(TAS_PLV32,i,-1,TAS_PLV32);
				fill_fsm(TAS_PLV64,i,-1,TAS_PLV64);
				fill_fsm(TAS_MLV64,i,-1,TAS_MLV64);
			}
			break;

		case 3:
		case 6:
			//invalid
			break;

		case ParamType_Polygon_or_Modifier_Volume:
			{
				//right .. its complicated alirte

				for (int k=0;k<32;k++)
				{
					u32 uid = TaTypeLut::instance().table[k * 4];
					u32 vt=uid & 0x7f;

					bool v64 = vt == 5 || vt == 6 || vt == 11 || vt == 12 || vt == 13 || vt == 14;
					bool p64 = uid >> 31;

					ta_state nxt = p64 ? (v64 ? TAS_PLHV64 : TAS_PLHV32) :
										 (v64 ? TAS_PLV64  : TAS_PLV32 ) ;

					fill_fsm(TAS_PLV32,i,k,nxt,0,p64);
					fill_fsm(TAS_PLV64,i,k,nxt,0,p64);
				}
				

				//32B command, no state change
				fill_fsm(TAS_MLV64,i,-1,TAS_MLV64);

				//process and start list
				fill_fsm(TAS_NS,i,-1,TAS_NS,1);
			}
			break;

		case ParamType_Sprite:
			{
				//SPR: 32B -> expect 64B data (PL*)
				fill_fsm(TAS_PLV32,i,-1,TAS_PLV64);
				fill_fsm(TAS_PLV64,i,-1,TAS_PLV64);

				//invalid for ML

				//process and start list
				fill_fsm(TAS_NS,i,-1,TAS_NS,1);
			}
			break;

		case ParamType_Vertex_Parameter:
			{
				//VTX: 32 B -> Expect more of it
				fill_fsm(TAS_PLV32,i,-1,TAS_PLV32,0,0);

				//VTX: 64 B -> Expect next 32B
				fill_fsm(TAS_PLV64,i,-1,TAS_PLV64_H,0,1);

				//MVO: 64B -> expect next 32B
				fill_fsm(TAS_MLV64,i,-1,TAS_MLV64_H,0,1);

				//invalid for NS
			}
			break;
		}
	}
	//?

	fill_fsm(TAS_PLHV32,-1,-1,TAS_PLV32);  //64 PH -> expect V32
	fill_fsm(TAS_PLHV64,-1,-1,TAS_PLV64);  //64 PH -> expect V64

	fill_fsm(TAS_PLV64_H,-1,-1,TAS_PLV64); //64 VH -> expect V64
	fill_fsm(TAS_MLV64_H,-1,-1,TAS_MLV64); //64 MH -> expect M64
}

static const HollyInterruptID ListEndInterrupt[5]=
{
	holly_OPAQUE,
	holly_OPAQUEMOD,
	holly_TRANS,
	holly_TRANSMOD,
	holly_PUNCHTHRU
};


#ifdef FLYCAST_A35
[[gnu::cold, gnu::noinline]]
#endif
static void DYNACALL ta_handle_cmd(u32 trans, PCW pcw)
{
	u32 cmd = trans>>4;
	trans&=7;
	//printf("Process state transition: %d || %d -> %d \n",cmd,state_in,trans&0xF);

	if (cmd == 8)
	{
		//printf("Invalid TA Param %d\n", dat->pcw.ParaType);
	}
	else
	{
		if (pcw.ParaType == ParamType_End_Of_List)
		{
			if (ta_fsm_cl==7)
				ta_fsm_cl=pcw.ListType;
			//printf("List %d ended\n",ta_fsm_cl);

			if (settings.platform.isNaomi2())
				asic_RaiseInterruptBothCLX(ListEndInterrupt[ta_fsm_cl]);
			else
				asic_RaiseInterrupt(ListEndInterrupt[ta_fsm_cl]);
			ta_fsm_cl=7;
			trans=TAS_NS;
		}
		else if (pcw.ParaType == ParamType_Polygon_or_Modifier_Volume)
		{
			if (ta_fsm_cl==7)
				ta_fsm_cl=pcw.ListType;

			if (!IsModVolList(ta_fsm_cl))
				trans=TAS_PLV32;
			else
				trans=TAS_MLV64;

		}
		else if (pcw.ParaType == ParamType_Sprite)
		{
			if (ta_fsm_cl==7)
				ta_fsm_cl=pcw.ListType;

			//verify(!IsModVolList(ta_fsm_cl));	// fails with "F1 World Grand Prix for Dreamcast" and only with dynarec...
			trans=TAS_PLV32;
		}
		else
		{
			die("WTF ?\n");
		}
	}

	u32 state_in = (trans<<8) | (pcw.ParaType<<5) | (pcw.obj_ctrl>>2)%32;
	ta_cur_state=(ta_state)(ta_fsm[state_in]&0xF);
	verify(ta_cur_state<=7);
}

static OnLoad ol_fillfsm(&fill_fsm);

/*
Volume,Col_Type,Texture,Offset,Gouraud,16bit_UV

0   0   0   (0) x   invalid Polygon Type 0  Polygon Type 0
0   0   1   x   x   0       Polygon Type 0  Polygon Type 3
0   0   1   x   x   1       Polygon Type 0  Polygon Type 4

0   1   0   (0) x   invalid Polygon Type 0  Polygon Type 1
0   1   1   x   x   0       Polygon Type 0  Polygon Type 5
0   1   1   x   x   1       Polygon Type 0  Polygon Type 6

0   2   0   (0) x   invalid Polygon Type 1  Polygon Type 2
0   2   1   0   x   0       Polygon Type 1  Polygon Type 7
0   2   1   0   x   1       Polygon Type 1  Polygon Type 8
0   2   1   1   x   0       Polygon Type 2  Polygon Type 7
0   2   1   1   x   1       Polygon Type 2  Polygon Type 8

0   3   0   (0) x   invalid Polygon Type 0  Polygon Type 2
0   3   1   x   x   0       Polygon Type 0  Polygon Type 7
0   3   1   x   x   1       Polygon Type 0  Polygon Type 8

1   0   0   (0) x   invalid Polygon Type 3  Polygon Type 9
1   0   1   x   x   0       Polygon Type 3  Polygon Type 11
1   0   1   x   x   1       Polygon Type 3  Polygon Type 12

1   2   0   (0) x   invalid Polygon Type 4  Polygon Type 10
1   2   1   x   x   0       Polygon Type 4  Polygon Type 13
1   2   1   x   x   1       Polygon Type 4  Polygon Type 14

1   3   0   (0) x   invalid Polygon Type 3  Polygon Type 10
1   3   1   x   x   0       Polygon Type 3  Polygon Type 13
1   3   1   x   x   1       Polygon Type 3  Polygon Type 14

Sprites :
(0) (0) 0 (0) (0) invalid Sprite  Sprite Type 0
(0) (0) 1  x   (0) (1)     Sprite  Sprite Type 1

*/
//helpers 0-14
u32 TaTypeLut::poly_data_type_id(PCW pcw)
{
	if (pcw.Texture)
	{
		//textured
		if (pcw.Volume==0)
		{	//single volume
			if (pcw.Col_Type==0)
			{
				if (pcw.UV_16bit==0)
					return 3;           //(Textured, Packed Color , 32b uv)
				else
					return 4;           //(Textured, Packed Color , 16b uv)
			}
			else if (pcw.Col_Type==1)
			{
				if (pcw.UV_16bit==0)
					return 5;           //(Textured, Floating Color , 32b uv)
				else
					return 6;           //(Textured, Floating Color , 16b uv)
			}
			else
			{
				if (pcw.UV_16bit==0)
					return 7;           //(Textured, Intensity , 32b uv)
				else
					return 8;           //(Textured, Intensity , 16b uv)
			}
		}
		else
		{
			//two volumes
			if (pcw.Col_Type==0)
			{
				if (pcw.UV_16bit==0)
					return 11;          //(Textured, Packed Color, with Two Volumes)

				else
					return 12;          //(Textured, Packed Color, 16bit UV, with Two Volumes)

			}
			else if (pcw.Col_Type==1)
			{
				return TaTypeLut::INVALID_TYPE;
			}
			else
			{
				if (pcw.UV_16bit==0)
					return 13;          //(Textured, Intensity, with Two Volumes)

				else
					return 14;          //(Textured, Intensity, 16bit UV, with Two Volumes)
			}
		}
	}
	else
	{
		//non textured
		if (pcw.Volume==0)
		{	//single volume
			if (pcw.Col_Type==0)
				return 0;               //(Non-Textured, Packed Color)
			else if (pcw.Col_Type==1)
				return 1;               //(Non-Textured, Floating Color)
			else
				return 2;               //(Non-Textured, Intensity)
		}
		else
		{
			//two volumes
			if (pcw.Col_Type==0)
				return 9;               //(Non-Textured, Packed Color, with Two Volumes)
			else if (pcw.Col_Type==1)
				return TaTypeLut::INVALID_TYPE;
			else
				return 10;              //(Non-Textured, Intensity, with Two Volumes)
		}
	}
}
//0-4 | 0x80
u32 TaTypeLut::poly_header_type_size(PCW pcw)
{
	if (pcw.Volume == 0)
	{
		if ( pcw.Col_Type<2 ) //0,1
		{
			return 0  | 0;              //Polygon Type 0 -- SZ32
		}
		else if ( pcw.Col_Type == 2 )
		{
			if (pcw.Texture)
			{
				if (pcw.Offset)
				{
					return 2 | 0x80;    //Polygon Type 2 -- SZ64
				}
				else
				{
					return 1 | 0;       //Polygon Type 1 -- SZ32
				}
			}
			else
			{
				return 1 | 0;           //Polygon Type 1 -- SZ32
			}
		}
		else	//col_type ==3
		{
			return 0 | 0;               //Polygon Type 0 -- SZ32
		}
	}
	else
	{
		if ( pcw.Col_Type==0 ) //0
		{
			return 3 | 0;              //Polygon Type 3 -- SZ32
		}
		else if ( pcw.Col_Type==2 ) //2
		{
			return 4 | 0x80;           //Polygon Type 4 -- SZ64
		}
		else if ( pcw.Col_Type==3 ) //3
		{
			return 3 | 0;              //Polygon Type 3 -- SZ32
		}
		else
		{
			return TaTypeLut::INVALID_TYPE;
		}
	}
}

TaTypeLut::TaTypeLut()
{
	for (int i = 0; i < 256; i++)
	{
		PCW pcw;
		pcw.obj_ctrl = i;
		u32 rv = poly_data_type_id(pcw);
		u32 type = poly_header_type_size(pcw);

		if (type & 0x80)
			rv |= SZ64 << 30;
		else
			rv |= SZ32 << 30;

		rv |= (type & 0x7F) << 8;

		table[i] = rv;
	}
}

static u32 opbSize(int n)
{
	return n == 0 ? 0 : 16 << n;
}

static void markObjectListBlocks(int renderPass)
{
	u32 addr;
	u32 tile_size;
	getRegionTileAddrAndSize(addr, tile_size);
	addr += tile_size * renderPass;

	// Read the opaque pointer of the first tile and check that it's non-null (Naomi doom)
	u32 opbAddr = pvr_read32p<u32>(addr + 4);
	bool emptyOpaqueList = (opbAddr & 0x80000000) != 0;

	addr = TA_OL_BASE;
	const int tileCount = (TA_GLOB_TILE_CLIP.tile_y_num + 1) * (TA_GLOB_TILE_CLIP.tile_x_num + 1);
	// opaque
	u32 opBlockSize = opbSize(TA_ALLOC_CTRL & 3);
	if (emptyOpaqueList)
		addr += opBlockSize * tileCount;
	if (opBlockSize == 0 || emptyOpaqueList)
	{
		// skip modvols OPBs
		addr += opbSize((TA_ALLOC_CTRL >> 4) & 3) * tileCount;
		// transparent
		opBlockSize = opbSize((TA_ALLOC_CTRL >> 8) & 3);
		if (opBlockSize == 0)
		{
			// skip TR modvols OPBs
			addr += opbSize((TA_ALLOC_CTRL >> 12) & 3) * tileCount;
			// punch-through
			opBlockSize = opbSize((TA_ALLOC_CTRL >> 16) & 3);
			if (opBlockSize == 0) {
				INFO_LOG(PVR, "markObjectListBlocks: all lists are empty");
				return;
			}
		}
	}
	for (u32 y = 0; y <= TA_GLOB_TILE_CLIP.tile_y_num; y++)
		for (u32 x = 0; x <= TA_GLOB_TILE_CLIP.tile_x_num; x++)
		{
			pvr_write32p(addr, TA_OL_BASE);
			addr += opBlockSize;
		}
}

void ta_vtx_ListInit(bool continuation)
{
#ifdef FLYCAST_A35_TA_WORKER
	finishTaSubmission();
#endif
	if (!continuation)
		taRenderPass = 0;
	else
		taRenderPass++;
	SetCurrentTARC(TA_OL_BASE);
	ta_tad.ClearPartial();
	markObjectListBlocks(taRenderPass);

	ta_cur_state = TAS_NS;
	ta_fsm_cl = 7;
	if (settings.platform.isNaomi2())
		ta_parse_reset();
}

void ta_vtx_SoftReset()
{
#ifdef FLYCAST_A35_TA_WORKER
	finishTaSubmission();
#endif
	ta_cur_state = TAS_NS;
}

#ifdef FLYCAST_A35
[[gnu::cold, gnu::noinline]]
#endif
static void ta_packet_error(bool noContext)
{
	if (noContext)
		INFO_LOG(PVR, "Warning: data sent to TA prior to ListInit. Ignored");
	else
	{
		INFO_LOG(PVR, "Warning: TA data buffer overflow");
		asic_RaiseInterrupt(holly_MATR_NOMEM);
	}
}

static inline void advanceTaState(PCW pcw)
{
	const u32 current = ta_cur_state;
#ifdef FLYCAST_A35
	// A 32-byte vertex in an open 32-byte list leaves the FSM unchanged.
	if (likely(current == TAS_PLV32 && (pcw.full >> 29) == ParamType_Vertex_Parameter))
		return;
#endif
	u32 state_in = (current << 8) | (pcw.ParaType << 5) | ((pcw.obj_ctrl >> 2) & 31);

	u32 trans = ta_fsm[state_in];
	ta_cur_state = (ta_state)trans;
	bool must_handle = trans & 0xF0;


	if (likely(!must_handle))
	{
		return;
	}
	else
	{
		ta_handle_cmd(trans, pcw);
	}
}

#ifdef FLYCAST_A35_TA_WORKER
static std::unique_ptr<TaSubmissionQueue> taWorker;
static bool taWorkerConfigured;

void finishTaSubmission()
{
	if (taWorker != nullptr)
		taWorker->join();
}

void stopTaSubmission()
{
	taWorker.reset();
	taWorkerConfigured = false;
}

void logTaSubmission()
{
	if (taWorker != nullptr)
		__android_log_print(ANDROID_LOG_INFO, "FlycastTA", "packets=%llu waits=%llu wait_ns=%llu",
				(unsigned long long)taWorker->packets, (unsigned long long)taWorker->waits,
				(unsigned long long)taWorker->waitNs);
}
#endif

// With no current context SetCurrentTARC resets all three pointers to
// null. Only the first packet needs to check this and the previous end
// retained by ClearPartial. On later packets End() is the write pointer.
static inline bool packetSpace(u8 *dst)
{
	u8 *const root = ta_tad.thd_root;
	if (unlikely(dst == root))
	{
		if (unlikely(ta_ctx == nullptr))
		{
			ta_packet_error(true);
			return false;
		}
		dst = ta_tad.thd_old_data;
	}
	if (unlikely(dst >= root + TA_DATA_SIZE))
	{
		ta_packet_error(false);
		return false;
	}
	return true;
}

static void DYNACALL ta_thd_data32_i(const simd256_t *data)
{
	u8 *const dst = ta_tad.thd_data;
	if (unlikely(!packetSpace(dst)))
		return;

	const PCW pcw = *reinterpret_cast<const PCW *>(data);
	ta_tad.thd_data = dst + sizeof(*data);

#ifdef FLYCAST_A35_TA_WORKER
	if (!taWorkerConfigured)
	{
		if (config::ParallelTASubmission && !config::GGPOEnable && settings.content.gameId == "RDC-0140")
			taWorker = std::make_unique<TaSubmissionQueue>([](const SQBuffer& packet, u8 *destination) {
				std::memcpy(destination, &packet, sizeof(packet));
				advanceTaState(*reinterpret_cast<const PCW *>(&packet));
			});
		taWorkerConfigured = true;
	}
	if (taWorker != nullptr)
	{
		// A list end can raise an immediate Holly interrupt. Process it
		// on SH4 after the previous asynchronous packets are complete.
		if (pcw.ParaType != ParamType_End_Of_List)
		{
			taWorker->append(data, dst);
			return;
		}
		taWorker->join();
	}
#endif
	std::memcpy(dst, data, sizeof(*data));
	advanceTaState(pcw);
}

void DYNACALL ta_vtx_data32(const SQBuffer *data)
{
	ta_thd_data32_i((const simd256_t *)data);
}

#ifdef FLYCAST_A35_FIGHT_JIT
void DYNACALL TAWriteSQ(u32 address, const SQBuffer *buffers)
{
	const SQBuffer *packet = &buffers[(address >> 5) & 1];
	if (unlikely((address & 0x01800000) != 0))
		return TAWriteSQNonPolygon(address, packet);
	ta_thd_data32_i(reinterpret_cast<const simd256_t *>(packet));
}

// Read the packet in the same widths as the store queue producer, so
// the Cortex-A35 can forward each 64-bit store instead of draining it.
void DYNACALL sqWriteTAFast(u32 dest, Sh4Context *ctx)
{
	const u64 *src = reinterpret_cast<const u64 *>(&ctx->sq_buffer[(dest >> 5) & 1]);
	if (unlikely((dest & 0x01800000) != 0))
		return TAWriteSQNonPolygon(dest, reinterpret_cast<const SQBuffer *>(src));
#ifdef FLYCAST_A35_TA_WORKER
	if (unlikely(!taWorkerConfigured || taWorker != nullptr))
		return ta_thd_data32_i(reinterpret_cast<const simd256_t *>(src));
#endif
	u8 *const dst = ta_tad.thd_data;
	if (unlikely(!packetSpace(dst)))
		return;

	u64 w0, w1, w2, w3;
#if defined(__aarch64__)
	// Keep the compiler from merging these into 128-bit loads.
	asm("ldr %0, [%4]\n\t"
		"ldr %1, [%4, #8]\n\t"
		"ldr %2, [%4, #16]\n\t"
		"ldr %3, [%4, #24]"
		: "=&r"(w0), "=&r"(w1), "=&r"(w2), "=&r"(w3)
		: "r"(src) : "memory");
	// The buffer is written front to back; ask for the line 4 packets ahead.
	if (dst - ta_tad.thd_root + 128 < (ptrdiff_t)TA_DATA_SIZE)
		__builtin_prefetch(dst + 128, 1, 3);
#else
	std::memcpy(&w0, src, 8);
	std::memcpy(&w1, src + 1, 8);
	std::memcpy(&w2, src + 2, 8);
	std::memcpy(&w3, src + 3, 8);
#endif
	std::memcpy(dst, &w0, sizeof(w0));
	std::memcpy(dst + 8, &w1, sizeof(w1));
	std::memcpy(dst + 16, &w2, sizeof(w2));
	std::memcpy(dst + 24, &w3, sizeof(w3));
	ta_tad.thd_data = dst + sizeof(SQBuffer);

	PCW pcw;
	pcw.full = (u32)w0;
	advanceTaState(pcw);
}
#endif

void ta_vtx_data(const SQBuffer *data, u32 size)
{
#if defined(FLYCAST_A35) && !defined(FLYCAST_A35_TA_WORKER)
	// DMA can supply entire strips. In a 32-byte polygon list, consecutive
	// vertex packets have no FSM or interrupt side effects. Keep the write
	// pointer local until a different packet or the buffer limit. Route
	// initial packets, commands and overflows through the ordinary path.
	while (size != 0)
	{
		u8 *dst = ta_tad.thd_data;
		if (ta_cur_state == TAS_PLV32 && dst != ta_tad.thd_root)
		{
			const u8 *const end = ta_tad.thd_root + TA_DATA_SIZE;
			while (size && dst < end)
			{
				u32 pcw;
				std::memcpy(&pcw, data, sizeof(pcw));
				if ((pcw >> 29) != ParamType_Vertex_Parameter)
					break;
				std::memcpy(dst, data, sizeof(*data));
				dst += sizeof(*data);
				++data;
				--size;
			}
			ta_tad.thd_data = dst;
			if (size == 0)
				break;
		}
		ta_thd_data32_i(reinterpret_cast<const simd256_t *>(data));
		++data;
		--size;
	}
#else
	while (size >= 4)
	{
		ta_thd_data32_i((simd256_t *)data);
		data++;
		ta_thd_data32_i((simd256_t *)data);
		data++;
		ta_thd_data32_i((simd256_t *)data);
		data++;
		ta_thd_data32_i((simd256_t *)data);
		data++;
		size -= 4;
	}

	while (size > 0)
	{
		ta_thd_data32_i((simd256_t *)data);
		data++;
		size--;
	}
#endif
}
