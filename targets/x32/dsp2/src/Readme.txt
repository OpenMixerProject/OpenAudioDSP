When changing something within the system.svc, the memory mapping sometimes gets overwritten.
Here are the important changes to the app.ldf file to use external SDRAM and to split the
L1 RAM into 48-bit ProgramMemory (PM) and 32-bit DataMemory (DM) 


   mem_block1_pm48         { TYPE(PM RAM) START(0x000B0000) END(0x000B0554) WIDTH(48) } // 25% of block1 for ProgramMemory
   mem_block1_dm32         { TYPE(DM RAM) START(0x000B8800) END(0x000B9FFF) WIDTH(32) } // 75% of block1 for DataMemory and stack

   mem_block2_pm48         { TYPE(PM RAM) START(0x000C0000) END(0x000C1500) WIDTH(48) } // 95% of block2 for ProgramMemory
   mem_block2_dm32         { TYPE(DM RAM) START(0x000C1FF0) END(0x000C1FFF) WIDTH(32) } // 5% of block2 for DataMemory

   mem_sdram_data          { TYPE(DM RAM SYNCHRONOUS) START(0x04040000) END(0x0407EFFF) WIDTH(32) } // 1MB SDRAM for system-data, the last 4096 words are used by the RTA
   mem_sdram_audio         { TYPE(DM RAM SYNCHRONOUS) START(0x04080000) END(0x043FFFFF) WIDTH(32) } // 14MB SDRAM = 3M Words for audio-data (this memory is hidden for the CCES-linker)

   mem_flash               { TYPE(DM RAM ASYNCHRONOUS) START(0x08000000) END(0x083FFFFF) WIDTH(8) }

When these memories are defined, we have to define the individual sections:
	Block 0 is used for 100% 48-bit ProgramMemory (PM) by default
	Block 1 is split into 25% ProgramMemory and 75% 32-bit DataMemory (variables, PM data and the Stack-Memory)
	Block 2 is used for 48-bit ProgramMemory (PM)
	Block 3 is used for the Heap-Memory (8192 words): here are the objects of the loaded effects
	1MB of the external SD-RAM is used as DataMemory (EM) for slow data without start values
	14MB of the external SD-RAM is used for the individual effect-racks

No program code in the SD-RAM: the ADSP-21371 executes external code only from bank 0, but the SD-RAM
of the X32 is connected to bank 1. The linker reports an error if the code exceeds the internal memory.
The boot-kernel (371_spi) does not initialize the SD-RAM either, so the ldr-file must not contain data for it.

Interrupts: see interrupts.s. Do not use adi_int_InstallHandler(), it needs more than 1200 additional instructions.

      dxe_block2_pm_code
      {
         INPUT_SECTIONS( $OBJS_LIBS(seg_block2_code) )
         INPUT_SECTIONS( $OBJS_LIBS_INTERNAL(seg_pmco) )
         INPUT_SECTIONS( $OBJS_LIBS_NOT_EXTERNAL(seg_pmco) )
         INPUT_SECTIONS( $OBJS_LIBS(seg_pmco) )
      } > mem_block2_pm48
      
      dxe_block2_pm_data
      {
         INPUT_SECTIONS( $OBJS_LIBS(seg_pmda) )
      } > mem_block2_dm32

      dxe_sdram_audio
      {
         INPUT_SECTIONS( $OBJS_LIBS(seg_ext_audio) )
      } > mem_sdram_audio      
