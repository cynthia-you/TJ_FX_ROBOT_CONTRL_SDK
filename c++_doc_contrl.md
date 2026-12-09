# 天机-孚晞 机器人控制工具包 contrlSDK

## 机器人型号： MARVIN人形双臂, 单臂
## 版本： 1003
## 支持平台： LINUX 及 WINDOWS
## LINUX支持： ubuntu18.04 - ubuntu24.04
## 更新日期：2026-03

> **本文档解决什么问题**：C++ 控制库 `libMarvinSDK` 的接口说明——连接、订阅、切模式、下发指令、采集、PVT、末端通讯。
> **不包含**：正解/逆解/轨迹规划（见 [c++_doc_kine.md](c++_doc_kine.md)）。
>
> **两套接口并存**
> - **原接口**（§二）：所有参数设置必须在 `OnClearSet()` 与 `OnSetSend()` 之间；
> - **简明式接口**（§三）：一个函数完成“设参数 + 切模式”，内部检查错误，推荐新项目使用。
>
> **建议阅读顺序**
> 1. [README.md](README.md) 快速开始；
> 2. 本文档 §一 功能总览 → §三 简明式接口；
> 3. 需要老接口细节时再查 §二；
> 4. 规划相关跳到计算 SDK 文档。
>
> **配套示例**：[DEMO_C++/readme.md](DEMO_C++/readme.md)
> **AI 代理**：先读 [AI_GUIDE.md](AI_GUIDE.md)。

# ATTENTION
    1.  请先熟练使用MARVIN_APP或MarvinPlatform软件。操作APP可以让您更加了解marvin机器人的操作使用逻辑，便于后期用代码开发。
    2.  DEMO_C++/ 和 DEMO_PYTHON/ 下为接口使用DEMO。每个demo顶部有该DEMO的案例说明和使用逻辑，请您一定先阅读，根据现场情况修改后运行。
        这些demo的使用逻辑和使用参数为研发测试使用开发的，仅供参考，并非实际生产代码。
            比如:
                a.速度百分比和加速度百分比为了安全我们都设置为百分之十：10，在您经过丰富的测试后可调到全速100。
                b.参数设置之间sleep 1秒或者500毫秒， 实际上参数设置之间小睡1毫秒即可。
                c.设置目标关节后，测试里小睡几秒等机械臂运行到位，而在生产时可以通过循环订阅机械臂当前位置判断是否走到指定点位或者通过订阅低速标志来判断。
                d.刚度系数和阻尼系数的设置也是参考值，不同的控制器版本可能值会有提升，详询技术人员。


# 一、 控制SDK介绍
    contrlSDK为上位机控制机器人（双臂系统）的二次开发工具包
## 1.1 功能大类
### （1） 1KHz 通信
    下发指令和订阅机器人数据是1KHz 通信， 采用UDP通信。
### （2）控制状态切换
    ① 下使能
    ② 位置跟随模式
    ③ 位置PVT模式
    ④ 扭矩模式
        1) 关节阻抗控制/关节阻抗控制位置跟随
        2) 坐标阻抗控制/坐标阻抗控制位置跟随
        3) 力控制/力控制位置跟随
    ⑤ 协作释放

### （3）控制状态参数（1KHz）
    ① 参数
        1) 目标跟随速度加速度设定，（百分比，值范围0-100）
        2) 关节阻抗参数设定
        3) 坐标阻抗参数设定
        4) 力控制参数设定
        5) 工具运动学/动力学参数设定
    ② 指令
        1) 位置跟随目标指令 
        2) 力控目标指令 

### （4）数据反馈和采集（1KHz）
    ① 实时反馈
        1) 位置
        2) 速度
        3) 外编位置
        4) 电流
        5) 传感器扭矩
        6) 摩檫力
        7) 轴外力
    ② 数据采集
        1) 针对实时反馈数据可选择多达35项数据进行实时采集。

### （5）参数获取和设置

    ① 统一接口以参数名方式获取和设置所有参数。

## 1.2 SDK文档

[SDK首页](README.md)

[C++ 控制SDK 文档](c++_doc_contrl.md)

[PYTHON 控制SDK 文档](python_doc_contrl.md)

[C++ 运动计算SDK 文档]( c++_doc_kine.md)

[PYTHON 运动计算SDK 文档](python_doc_kine.md)

## 1.3 SDK库文件编译

    使用自动化编译脚本：
        master分支下marvinSDK_windows_100343.bat运行可自动编译C++和python调用的dll文件
        master分支下marvinSDK_ubuntu_100343.sh运行可自动编译C++和python调用的so文件

    手动编译指令 ：   
    编译c++调用的dll动态库:
        1)windows下使用MinGW编译dll动态库:
                控制SDK(contrlSDK100343): g++ *.cpp -Wall -O2 -shared -o libMarvinSDK.dll -lws2_32 -lwinmm -DCMPL_WIN
                运动学SDK(kinematicsSDK): g++ *.cpp *.c -Wall -O2 -fPIC -shared -o libKine.dll
        编译的libKine.dll 和 libMarvinSDK.dll 供WINDOWS下C++使用
    
    编译so动态库:
        linux设备编译:
            控制SDK(contrlSDK100343)，以下方法均可编译: 
                1. g++ *.cpp  -Wall -O2 -fPIC -shared -o libMarvinSDK.so -lpthread -lrt -DCMPL_LIN
                2./contrlSDK100343/makefile 生成libMarvinSDK.so
            运动学SDK(kinematicsSDK)，以下方法均可编译: 
                1. g++ *.cpp  -Wall -O2 -fPIC -shared -o libKine.so -lpthread -lrt 
                2./kinematicsSDK/makefile 生成libKine.so
        编译的libKine.so 和 libMarvinSDK.so 供编译机器下的下C++和python使用



### 1.4 不使用动态库，源码调用

    使用contrlSDK100343为例, 假设调用代码文件main.cpp在和 contrlSDK 同级目录文件夹workspace下， 
    目录树为：
    ...
    |---contrlSDK100343
    |---workspace
        |--- main.cpp
    ...


    则编译指令为：
    1）windows下编译指令：
    g++ -Wall main.cpp ../contrlSDK100343/*.cpp -I../contrlSDK100343 -o main.exe -lws2_32 -lwinmm -DCMPL_WIN

    2）linux下编译指令：
    g++ -Wall main.cpp ../contrlSDK100343/*.cpp -I../contrlSDK100343 -o main -lpthread -lrt -DCMPL_LIN

    编译完成后，会生成
    ...
    |---contrlSDK100343
    |---workspace
        |--- main.cpp
        |--- main.exe or main
    ...


    

## 1.4 控制机器人的主要逻辑

    机器人控制的主逻辑为:
        UDP连接机器人,通过接收数的更新据确认为有效连接
        |
        设置预期控制状态下对应的参数（速度，加速度，刚度，阻尼等），再设置控制状态
        |
        下发关节指令/力指令
        |
        ...
        |
        任务完成,释放机器人以便别的程序或者用户连接机器人

## 1.5  接口详解
[控制SDK MarvinSDK.h](contrlSDK/MarvinSDK.h)
    
    注意：所有左右臂相关接口都是后缀_A或_B表示， _A 为左臂 _B 为右臂


# 二、接口介绍
## （1）连接和释放运行内存
bool OnLinkTo(FX_UCHAR ip1, FX_UCHAR ip2, FX_UCHAR ip3, FX_UCHAR ip4);

    DEMO:  
    bool init = OnLinkTo(192,168,1,190);
    if (!init) 
    {
        printf("failed:端口占用，连接失败!\n");
    } else 
    {
        //防总线通信异常,先清错
        usleep(100000);
        OnClearSet();
        OnClearErr_A();
        OnClearErr_B();
        OnSetSend();
        usleep(100000);

        int motion_tag = 0;
        int frame_update = 0;

        for (int i = 0; i < 5; i++) 
        {
            OnGetBuf(&dcss);
            std::cout << "connect frames :" << dcss.m_Out[0].m_OutFrameSerial << std::endl;

            if (dcss.m_Out[0].m_OutFrameSerial != 0 &&
                frame_update != dcss.m_Out[0].m_OutFrameSerial) {
                motion_tag++;
                frame_update = dcss.m_Out[0].m_OutFrameSerial;
            }
            usleep(100000);
        }

        if (motion_tag > 0) 
        {
            printf("success:机器人连接成功!\n");
        } else 
        {
            printf "failed:机器人连接失败!\n");
        }
    }
     // 1 基于UDP 连接并不代表数据已经开始发送，只有在控制器接收到发送数据之后才会向上位机开始1000HZ的周期性状态数据发送。
	 // 2 仅需连接一次，就可以和双臂通信：设置参数，下发指令，订阅机器人实时数据。
	 

bool OnRelease();

    释放内存后，要获取机器人的控制，需再次连接

## （2）系统及系统更新相关
long OnGetSDKVersion();

    获取SDK版本:为SDK大版本

	 如果需要获取控制器小版本，使用:
      char paraName[30]="VERSION";
      long retValue=0;
      OnGetIntPara(paraName,&retValue);
      printf("CONTRL VERSION: %ld\n", retValue);
	  //结果为1003**， **对应小版本号。 如100335, 即大版本号:1003,子版本35


bool OnUpdateSystem(char* local_path);

    更新系统，更新文件为本机本机绝对路径

bool OnDownloadLog(char* local_path);

    获取系统日志，下载到本机绝对路径


bool OnSetReboot();

    软重启，仅控制板重启


bool OnSetShutdown(int sec);

    控制器关机，需 SDK 版本 >= 100343009 且控制器版本 >= 100343036
    sec: 关机延时（单位：秒）


## （3）系统日志开关
void OnLogOn();

    全局日志开， 日志信息将全部打印，包括1000HZ频率日志以及清空待发送数据缓冲区日志信息
void OnLogOff();

    全局日志关
void OnLocalLogOn();

    主要日志开，打印显示主要指令接口信息
void OnLocalLogOff();

    主要日志关

## （4）急停、获取错误码和清错
void OnEMG_A();

void OnEMG_B();

void OnEMG_AB();

    两条手臂开单独软急停也可同时软急停

void OnGetServoErr_A(long ErrCode[7]);

void OnGetServoErr_B(long ErrCode[7]);

    获取指定手臂的伺服错误码，长度为7，十进制
    注意连接机器人小睡半秒后，应清错
    获取错误码不为0时，应清错
    订阅回来的机器人当前状态有错时候，应清错

    如果清错后仍然无法使能连接，则说明驱动器存在错误需要断电重启。

void OnClearErr_A();

void OnClearErr_B();

    清除指定手臂的错误/复位

## （5）实时订阅机器人数据
bool OnGetBuf(DCSS * ret);


    DCSS结构体及信息细节，获取回来的数据都是双臂的数据，如果是单臂，数据索引第0位。
    typedef struct
    {
        FX_INT32   m_CurState;	///* 当前状态 */ 
        FX_INT32   m_CmdState;	///* 指令状态 */ 
        FX_INT32   m_ERRCode;	///* 错误码   */
    }StateCtr;
    

    typedef struct
    {
        FX_INT32 	m_OutFrameSerial;   	///* 输出帧序号   0 -  1000000 取模， 通过这个值刷新可判断UDP是否互通可收发数据*/
        FX_FLOAT    m_FB_Joint_Pos[7];		///* 反馈关节位置 */							0-6
        FX_FLOAT    m_FB_Joint_Vel[7];		///* 反馈关节速度 */							10-16
        FX_FLOAT    m_FB_Joint_PosE[7];		///* 反馈关节位置(外编) */					20-26
        FX_FLOAT    m_FB_Joint_Cmd[7];		///* 位置关节指令 */							30-36
        FX_FLOAT    m_FB_Joint_CToq[7];		///* 反馈关节电流 */							40-46
        FX_FLOAT    m_FB_Joint_SToq[7];		///* 反馈关节扭矩 */							50-56
        FX_FLOAT    m_FB_Joint_Them[7];		///* 反馈关节温度 */
        FX_FLOAT    m_EST_Joint_Firc[7];	///* 关节摩檫力估计值 */						60-66
        FX_FLOAT    m_EST_Joint_Firc_Dot[7];	///* 关节力扰动估计值微分 */				70-76
        FX_FLOAT    m_EST_Joint_Force[7];	///* 关节力扰动估计值 */						80-86
        FX_FLOAT    m_EST_Cart_FN[6];		///* 末端扰动估计值 */						90-95
        FX_UCHAR    m_TipDI;                ///* 是否按住拖动按钮信号 */	
        FX_UCHAR    m_LowSpdFlag;			///* 机器人停止运动标志， 可用于判断是否运动到位。 */	
        FX_CHAR     m_pad[1];               ///* 填充，没有实义 */
	    FX_UCHAR	m_TrajState;			//规划状态： 0: no traj; 1: receving; 2: recevied; >=3: running traj
    }RT_OUT; ///* 机器人反馈数据*/
    
    typedef struct
    {
        FX_INT32 m_RtInSwitch;  	 	///* 实时输入开关 用户实时数据 进行开关设置 0 -  close rt_in ;1- open rt_in*/
        FX_INT32 m_ImpType;             ///*阻抗类型*/
        FX_INT32 m_InFrameSerial;    	///* 输入帧序号   0 -  1000000 取模*/
        FX_INT16 m_FrameMissCnt;    	///* 丢帧计数*/
        FX_INT16 m_MaxFrameMissCnt;		///* 开 启 后 最 大 丢 帧 计 数 */
    
        FX_INT32 m_SysCyc;    			///* 0 -  1000000 */
        FX_INT16 m_SysCycMissCnt;		///* 实 时 性  Miss 计 数*/
        FX_INT16 m_MaxSysCycMissCnt;	///* 开 启 后 最 大 实 时 性Miss 计 数 */
    
        FX_FLOAT m_ToolKine[6];			///* 工 具 运 动 学 参 数 */ 1
        FX_FLOAT m_ToolDyn[10];			///* 工 具 动 力 学 参 数 */ 1
    
        FX_FLOAT m_Joint_CMD_Pos[7];	///* 关 节 位 置 指 令 */         7     
        FX_INT16 m_Joint_Vel_Ratio;		///* 关 节 速 度 限 制 百分比*/        2
        FX_INT16 m_Joint_Acc_Ratio;		///* 关 节 加 速 度 限 制  百分比*/    2
    
        FX_FLOAT m_Joint_K[7]; 			///* 关节阻抗刚度K指令*///3
        FX_FLOAT m_Joint_D[7]; 			///* 关节阻抗阻尼D指令*///3
    
        FX_INT32 m_DragSpType; 			///* 零空间类型*///5
        FX_FLOAT m_DragSpPara[6]; 		///* 零空间参数类型*///5
        
        FX_INT32 m_Cart_KD_Type;		///* 坐标阻抗类型*/
        FX_FLOAT m_Cart_K[6]; 			///* 坐标阻抗刚度K指令*///4
        FX_FLOAT m_Cart_D[6]; 			///* 坐标阻抗阻尼D指令*///4

    
        FX_INT32  m_Force_FB_Type;		///* 力控反馈源类型*/
        FX_INT32  m_Force_Type;			///* 力控类型*///6
        FX_FLOAT  m_Force_Dir[6];		///* 力控方向6维空间方向*///6
        FX_FLOAT  m_Force_PIDUL[7];		///* 力控pid*///6
        FX_FLOAT  m_Force_AdjLmt;		///* 允许调节最大范围*///6
    
        FX_FLOAT  m_Force_Cmd;			///* 力控指令*///8
    
        FX_UCHAR m_SET_Tags[16];        ///* 设置TAG*///
        FX_UCHAR m_Update_Tags[16];     ///* 更新TAG*///
    
        FX_UCHAR m_PvtID;   ///* 设置的PVT号*///
        FX_UCHAR m_PvtID_Update;  ///* PVT号更新情况*///
        FX_UCHAR m_Pvt_RunID;    // 0: no pvt file; 1~99: 用户上传的PVT
        FX_UCHAR m_Pvt_RunState; // 0: idle空闲; 1: loading正在加载 ; 2: running正在运行; 3: error出错啦
    
    }RT_IN;  ///* 给机器人发送的最新指令*/
    
    typedef struct
    {
        StateCtr m_State[2]; //获取状态结构信息
        RT_IN    m_In[2]; //获取输入的最近历史指令信息
        RT_OUT	 m_Out[2]; //获取机器人当前反馈数据
    
        ///*获取机器人配置参数， 结合（6）配置机器人参数相关*/ 
        FX_CHAR m_ParaName[30]; // 参数名称
        FX_UCHAR m_ParaType; //参数的类型 0: FX_INT32; 1: FX_DOUBLE; 2: FX_STRING
        FX_UCHAR m_ParaIns;  // DCSS CfgOperationType
        FX_INT32 m_ParaValueI; // FX_INT32 value
        FX_FLOAT m_ParaValueF; // FX_FLOAT value
        FX_INT16 m_ParaCmdSerial; // from PC
        FX_INT16 m_ParaRetSerial; // working: 0; finish: cmd serial; error cmd_serial + 100
    }DCSS; 

    demo:设置指令后查看设定的指令，订阅机器人当前数据
              double K[7] = {2000,2000,2000,10,10,10,0}; //预设为参数最大上限，供参考。
              double D[7] = {0.1,0.1,0.1,0.3,0.3,1};//预设为参数最大上限，供参考。
              int type = 2; //type = 1 关节阻抗;type = 2 坐标阻抗;type = 3 力控
            
              OnClearSet();
              OnSetCartKD_A(K, D,type) ;
              OnSetSend();
              usleep(100000);
            
              OnClearSet();
              OnSetJointLmt_A(10, 10) ;
              OnSetSend();
              usleep(100000);

              OnClearSet();
              OnSetTargetState_A(3) ; //3:torque mode; 1:position mode; 
              OnSetImpType_A(2) ;//type = 1 关节阻抗;type = 2 坐标阻抗;type = 3 力控
              OnSetSend();
              usleep(100000);
            
              DCSS t;//实例化订阅数据结构体， 连接后只需实例化一次
              OnGetBuf(&t); //订阅数据
              //打印订阅A臂数据
              printf("current state of A arm:%d\n",t.m_State[0].m_CurState);
              printf("cmd state of A arm:%d\n",t.m_State[0].m_CmdState);
              printf("error code of A arms:%d\n",t.m_State[0].m_ERRCode);
              printf("CMD of impedance:%d\n",t.m_In[0].m_ImpType);
              printf("CMD of vel and acc:%d %d\n",t.m_In[0].m_Joint_Vel_Ratio,t.m_In[0].m_Joint_Acc_Ratio);
            
              printf("CMD of cart D=[%lf %lf %lf %lf %lf %lf %lf]\n",t.m_In[0].m_Cart_K[0],
                                                                      t.m_In[0].m_Cart_K[1],
                                                                      t.m_In[0].m_Cart_K[2],
                                                                      t.m_In[0].m_Cart_K[3],
                                                                      t.m_In[0].m_Cart_K[4],
                                                                      t.m_In[0].m_Cart_K[5],
                                                                      t.m_In[0].m_Cart_K[6]);
              printf("CMD of cart D=[%lf %lf %lf %lf %lf %lf %lf]\n",t.m_In[0].m_Cart_D[0],
                                                                      t.m_In[0].m_Cart_D[1],
                                                                      t.m_In[0].m_Cart_D[2],
                                                                      t.m_In[0].m_Cart_D[3],
                                                                      t.m_In[0].m_Cart_D[4],
                                                                      t.m_In[0].m_Cart_D[5],
                                                                      t.m_In[0].m_Cart_D[6]);
              printf("CMD of cart type=%d\n",t.m_In[0].m_Cart_KD_Type);
            
              // joints pose 
              double joints[7] = {10,20,30,40,50,60,70};
              OnClearSet();
              OnSetJointCmdPos_A(joints);
              OnSetSend();
              usleep(100000);
            
              //订阅刷新A臂数据
              OnGetBuf(&t);
             
              printf("CMD joints of arm A :%lf %lf %lf %lf %lf %lf %lf \n",t.m_In[0].m_Joint_CMD_Pos[0],
                                                                          t.m_In[0].m_Joint_CMD_Pos[1],
                                                                          t.m_In[0].m_Joint_CMD_Pos[2],
                                                                          t.m_In[0].m_Joint_CMD_Pos[3],
                                                                          t.m_In[0].m_Joint_CMD_Pos[4],
                                                                          t.m_In[0].m_Joint_CMD_Pos[5],
                                                                          t.m_In[0].m_Joint_CMD_Pos[6]);
              printf("current joints of arm A :%lf %lf %lf %lf %lf %lf %lf \n",t.m_Out[0].m_FB_Joint_Pos[0],
                                                                                t.m_Out[0].m_FB_Joint_Pos[1],
                                                                                t.m_Out[0].m_FB_Joint_Pos[2],
                                                                                t.m_Out[0].m_FB_Joint_Pos[3],
                                                                                t.m_Out[0].m_FB_Joint_Pos[4],
                                                                                t.m_Out[0].m_FB_Joint_Pos[5],
                                                                                t.m_Out[0].m_FB_Joint_Pos[6]);

              //查看B臂当前关节位置,获取回来的数据都是双臂的数据，B索引1，如：t.m_Out[1]， t.m_In[1], t.m_State[1]
              printf("current joints of arm B :%lf %lf %lf %lf %lf %lf %lf \n",t.m_Out[1].m_FB_Joint_Pos[0],
                                                                                t.m_Out[1].m_FB_Joint_Pos[1],
                                                                                t.m_Out[1].m_FB_Joint_Pos[2],
                                                                                t.m_Out[1].m_FB_Joint_Pos[3],
                                                                                t.m_Out[1].m_FB_Joint_Pos[4],
                                                                                t.m_Out[1].m_FB_Joint_Pos[5],
                                                                                t.m_Out[1].m_FB_Joint_Pos[6]);
    
    还有注意， 状态值的含义，参考：
    typedef enum
    {
        ARM_STATE_IDLE = 0,             //////// 下伺服
        ARM_STATE_POSITION = 1,			//////// 位置跟随
        ARM_STATE_PVT = 2,				//////// PVT
        ARM_STATE_TORQ = 3,				//////// 扭矩
        ARM_STATE_RELEASE = 4,			//////// 协作释放
    
        ARM_STATE_ERROR = 100, ////报错了，清错
        ARM_STATE_TRANS_TO_POSITION = 101, //////// 正常，切换过程,但是如果一直是这个值就是切换失败.
        ARM_STATE_TRANS_TO_PVT = 102, //////// 正常，切换过程,但是如果一直是这个值就是切换失败.
        ARM_STATE_TRANS_TO_TORQ = 103, //////// 正常，切换过程,但是如果一直是这个值就是切换失败.
        ARM_STATE_TRANS_TO_RELEASE = 104,//////// 正常，切换过程,但是如果一直是这个值就是切换失败.
	    ARM_STATE_TRANS_TO_IDLE = 109, //////// 正常，切换过程,但是如果一直是这个值就是切换失败.
    }ArmState;
    

## （6）配置机器人参数相关(参数名见robot.ini文件)
### 读取整形和浮点参数信息：
long OnGetIntPara(char paraName[30],long * retValue);

    DEMO：获取左臂第一关节编码器单圈脉冲
    char name[30];
    long res;
    memset(name, 0, 30);
    sprintf(name, "R.A0.L%d.BASIC.EncRes", 0);
    if (OnGetIntPara(name, &res) != 0)
    {
        AfxMessageBox("Get K Err");
        return;
    }
long OnGetFloatPara(char paraName[30],double * retValue);

    DEMO：获取右臂7个关节位置上限
    char name[30];
    long i;
    for ( i = 0; i < 7; i++)
    {
        memset(name, 0, 30);
        sprintf(name, "R.A0.L%d.BASIC.LimitPos",i);
        OnGetFloatPara(name, &m_RunLmt[0].m_pos_u[i]);
    }


### 设置整形和浮点参数信息：
long OnSetIntPara(char paraName[30],long setValue);

    设置整形配置参数
long OnSetFloatPara(char paraName[30], double setValue);

    设置浮点配置参数

### 保存参数
long OnSavePara();

    返回值说明如下
    return -1/-2,               /////// 保存失败
    return ParaRetSerial,       /////// 保存参数的序号


## （7）数据采集和保存相关

bool OnStartGather(long targetNum, long targetID[35], long recordNum);

    targetNum采集列数 （1-35列）
    targetID[35] 对应采集数据ID序号  
            左臂序号：
                0-6  	左臂关节位置 
                10-16 	左臂关节速度
                20-26   左臂外编位置
                30-36   左臂关节指令位置
                40-46	左臂关节电流（千分比）
                50-56   左臂关节传感器扭矩NM
                60-66	左臂摩擦力估计值
                70-76	左臂摩檫力速度估计值
                80-85   左臂关节外力估计值
                90-95	左臂末端点外力估计值
            右臂对应 + 100

    recordNum  采集行数 ，小于1000会采集1000行，设置大于一百万行会采集一百万行
    DEMO
    long targetNum = 2;
    long targetID[35] = {11, 31, 0, 0, 0, 0, 0,
                            0, 0, 0, 0, 0, 0, 0,
                            0, 0, 0, 0, 0, 0, 0,
                            0, 0, 0, 0, 0, 0, 0,
                            0, 0, 0, 0, 0, 0, 0}
    long recordNum = 500
    OnStartGather(targetNum, targetID, recordNum)

bool OnStopGather();

    中途停止采集
    在行数采集满后会自动停止采集,若需要中途停止采集调用本函数并等待1ms之后会停止采集。

bool OnSaveGatherData(char * path);

    path 保存到本机绝对路径
    在停止采集并且存在采集数据的情况下，可以将数据保存到文件
bool OnSaveGatherDataCSV(char* path);

    以CSV格式保存采集数据，保存到本机绝对路径
    在停止采集并且存在采集数据的情况下，可以将数据保存到文件

## （8）末端通信模组指令收发相关
### 注意，无指令发送到末端模组，读取返回为0,使用逻辑为： 清缓存---发数据---读数据  或者： 读数据---清缓存---发数据---读数据
### 清除指定手臂的缓存数据
bool OnClearChDataA();

bool OnClearChDataB();

### 获取指定手臂的末端通信模块数据
long OnGetChDataA(unsigned char data_ptr[256], long* ret_ch);

long OnGetChDataB(unsigned char data_ptr[256], long* ret_ch);
    
    data_ptr[256]为数据，最长可收256长度字节
    ret_ch：信息来源。 1：‘C’端; 2：com1; 3:com2

### 设置指定手臂的末端通信模块的指令数据
bool OnSetChDataA(unsigned char data_ptr[256], long size_int,long set_ch);

bool OnSetChDataB(unsigned char data_ptr[256], long size_int, long set_ch);

    data_ptr[256]：数据
    size_int：数据长度，不能超过256
    set_ch：发送通道。 1：‘C’端; 2：com1; 3:com2
    数据可发原始字节数据例如 b'0x00 0x101'  或者HEX数据"00 B1"


## （9）上传PVT文件 
bool OnSendPVT_A(char* local_file, long serial);

bool OnSendPVT_B(char* local_file, long serial);

    local_file 本地文件绝对路径
    pvt_id     对应PVT路径号 （1-99）
    PVT文件格式见：c++_linux/DEMO_SRS_Left.fmv
    数据首行为行数和列数信息，“PoinType=9@9341 ”表示该PVT文件含9列数据，一共9341个点位。
    数据为什么是9列？ 首先前八列为关节角度， 为什么是8？ 我们预留了8关节，人形臂为7自由度，前7个有效值，第八列都填充0，
    好的，第九列，第九列是个标记列，全填0即可。


    

## （10）指令发送  可以以1000HZ频率进行发送
//清空待发送数据缓冲区
bool OnClearSet();

//发送指令
bool OnSetSend();
//发送指令给机器人 设置等待指令响应最大时间：time_out，返回为控制器接收到指令的延时时间
long OnSetSendWaitResponse(long time_out);

    发送指令
    以下指令必须在OnClearSet()和中间OnSetSend()/OnSetSendWaitResponse(long time_out)设置生效：
    ////×以下指令可以单条发送，也可以多条一起发送发×/////
   // 注意 以下的API都要在 OnClearSet() 和 OnSetSend()/OnSetSendWaitResponse(long time_out)之间使用 //

	//清伺服错误,在使用OnLinkTo接口后,立即清错以防总线通讯异常导致
	//清除左臂错误
	void OnClearErr_A();
	//清除右臂错误
	void OnClearErr_B();

	//设置保存参数开始采集数据
	bool OnStartGather(long targetNum, long targetID[35], long recordNum);
	//停止数据采集
	bool OnStopGather();

    //设置指定手臂的工具参数:运动学和动力学参数,运动学参数使正解到TCP, 动力学使扭矩模式可以正常使用
    //设置左臂工具的运动学和动力学参数
	bool OnSetTool_A(double kinePara[6], double dynPara[10]);
    //设置右臂工具的运动学和动力学参数
	bool OnSetTool_B(double kinePara[6], double dynPara[10]);

	//切换到控制模式之前先设参数//
	//1 设置指定手臂的速度和加速度（百分比，值范围0-100）,注意PVT和拖动不受该速度限制
	//设置左臂运动的速度百分比和加速度百分比
	bool OnSetJointLmt_A(int velRatio, int AccRatio);
	//设置右臂运动的速度百分比和加速度百分比
	bool OnSetJointLmt_B(int velRatio, int AccRatio);
	//2 设置指定手臂的关节阻抗参数, 在扭矩模式关节阻抗模式下,即 OnSetTargetState_A(3) && OnSetImpType_A(1) 下参数才有意义(以左臂为例)
	//设置左臂工具关节阻抗的刚度和阻尼参数
	FX_DLL_EXPORT bool OnSetJointKD_A(double K[7], double D[7]);
	//设置右臂工具关节阻抗的刚度和阻尼参数
	bool OnSetJointKD_B(double K[7], double D[7]);
	//3 设置指定手臂的迪卡尔阻抗参数, 在扭矩模式迪卡尔阻抗模式下,即 OnSetTargetState_A(3) && OnSetImpType_A(2) 下参数才有意义(以左臂为例)
	//设置左臂工具笛卡尔阻抗的刚度和阻尼参数，以及阻抗类型（ type=2）
	bool OnSetCartKD_A(double K[7], double D[7], int type);
	//设置右臂工具笛卡尔阻抗的刚度和阻尼参数，以及阻抗类型（ type=2）
	bool OnSetCartKD_B(double K[6], double D[6],int type);
	//4 如果使用力控模式,在扭矩模式力控模式下,即 OnSetTargetState_A(3) && OnSetImpType_A(3) 以下两个指令连用
	//4.1 设置指定手臂的力控参数：力控参数和力控值一起设置才有效果
	//设置左臂力控参数
	bool OnSetForceCtrPara_A(int fcType, double fxDir[6], double fcCtrlPara[7], double fcAdjLmt);
	//设置右臂力控参数
	bool OnSetForceCtrPara_B(int fcType, double fxDir[6], double fcCtrlPara[7], double fcAdjLmt);
	//4.2 设置指定手臂的力值
	//设置左臂力控目标
	bool OnSetForceCmd_A(double force);
	//设置右臂力控目标
	bool OnSetForceCmd_B(double force);

	//设置指定手臂的目标状态:0下使能 1位置 2PVT 3扭矩 4协作释放
	//设置左臂模式
	bool OnSetTargetState_A(int state);
    //设置右臂模式
	bool OnSetTargetState_B(int state);

	//设置指定手臂的扭矩类型:1关节 2迪卡尔 3力
	//设置左臂阻抗类型
	bool OnSetImpType_A(int type);
	//设置右臂阻抗类型
	bool OnSetImpType_B(int type);

	//设置指定手臂的拖动类型,0退出拖动；1关节拖动(进拖动前必须先进关节阻抗模式)；2-5迪卡尔拖动(进每一种迪卡尔拖动前必须先进迪卡尔阻抗模式)
	//设置左臂工具拖动类型
	bool OnSetDragSpace_A(int dgType);
	//设置右臂工具拖动类型
	bool OnSetDragSpace_B(int dgType);

	//设置指定手臂的目标关节位置:位置模式扭矩模式下的关节指令
	//设置左臂目标关节角度
	bool OnSetJointCmdPos_A(double joint[7]);
	//设置右臂目标关节角度
	bool OnSetJointCmdPos_B(double joint[7]);

	//设置指定手臂的PVT号并立即运行该轨迹,需在PVT模式下,即OnSetTargetState_A(2)才会生效(以左臂为例)
	//选择在左臂运行的PVT号并立即n运行轨迹
	bool OnSetPVT_A(int id);
	//选择在右臂运行的PVT号并立即n运行轨迹
	bool OnSetPVT_B(int id);

    // 注意 以上的API都要在 OnClearSet() 和 OnSetSend()之间使用 //
    ////×以下指令可以单条发送，也可以多条一起发送发×/////

    DEMO:
    OnClearSet()   
    OnSetJointCmdPos_A(XXX) // 设置左臂目标关节位置
    OnSetJointCmdPos_B(XXX) // 设置右臂目标关节位置
    OnSetForceCmd_A(XXX)    // 设置左臂力控位置
    OnSetForceCmd_B(XXX)    // 设置右臂力控位置
    OnSetSend()

## （11）设置指定手臂的目标状态
bool OnSetTargetState_A(int state);

bool OnSetTargetState_B(int state);
    
    state取值如下： 
    0,         //下伺服
    1,	       // 位置跟随
    2,		   // PVT
    3,		   // 扭矩
    4，        //协作释放，用于机器人撞机扭在一起，位置模式不能用情况下


## （12）设置指定手臂在扭矩模式下阻抗类型
bool OnSetImpType_A(int type);

bool OnSetImpType_B(int type);

    type取值如下：
    1,       // 关节阻抗
    2,       // 坐标阻抗
    3,       // 力控 
    需要在OnSetTargetState_A（3）状态

## （13）设置指定手臂的关节跟随速度/加速度
bool OnSetJointLmt_A(int velRatio, int AccRatio)

bool OnSetJointLmt_B(int velRatio, int AccRatio)

    velRatio 速度百分比， 全速100, 安全起见，调试期间设为10
    AccRatio 加速度百分比， 全速100, 安全起见，调试期间设为10

## （14）设置指定手臂的工具信息
bool OnSetTool_A(double kinePara[6], double dynPara[10]);

bool OnSetTool_B(double kinePara[6], double dynPara[10]);

    kinePara: 运动学参数 XYZABC 单位毫米和度
    dynPara:  动力学参数分别为 质量M  质心[3]:mx,my,mz 惯量I[6]:XX,XY,XZ,YY,YZ,ZZ

## （15）设置指定手臂的关节阻抗参数
bool OnSetJointKD_A(double K[7], double D[7])

bool OnSetJointKD_B(double K[7], double D[7])

    K 设置每个轴的的力为刚度参数(N*m/deg)。 如K=[2,2,2,1,1,1,1]，第1到3轴有2N作为刚度系数参与控制计算，第4到7轴有1N作为刚度系数参与控制计算。
    D 阻尼比例系数，设置范围0~1。
	注：1.参数在不同构型下的表现不同，请自行调节值到合适范围

## （16）设置指定手臂的坐标阻抗参数
bool OnSetCartKD_A(double K[7], double D[7], int type)

bool OnSetCartKD_B(double K[7], double D[7], int type)

    K[0]-k[2] x,y,z 平移方向每米的控制力（ N*m ）
    K[3]-k[5] rx,ry,rz 旋转弧度的控制力（N*m/rad）
    K[6] 零空间总和刚度参数（N*m/rad）  
    D[0]-D[5] 阻尼比例系数，设置范围0~1
    D[6] 零空间总和阻尼比例系数，设置范围0~1

    # 在笛卡尔阻抗模式下：
            刚度系数： 1-3平移方向刚度系数不超过12000, 4-6旋转方向不超过600。 零空间刚度范围20~100
            阻尼系数： 平移和旋转阻尼系数0~1之间 

            零空间控制是保持末端固定不动，手臂角度运动的控制方式。
			注：1.参数在不同构型下的表现不同，请自行调节值到合适范围



## （17）设置指定手臂的力控参数和力控指令
bool OnSetForceCtrPara_A(int fcType, double fxDir[6], double fcCtrlPara[7], double fcAdjLmt)
bool OnSetForceCmd_A(double force)

    force目标力 单位N或者N×M

    fcType 力控类型 
        0- -坐标空间力控
        1- 工具空间力控(暂未实现)
    fxDir力控方向，需要控制方向设1，目前只支持 X,Y,Z控制方向。 如控制X方向{1,0,0,0,0,0}
    fcCtrlPara 控制参数, 目前全0
    fcAdjLmt 允许的调节范围, 厘米

    DEMO：
	//设置力控参数，设置是在Y轴方向有5厘米的调节范围
	int fcType=0; // current only support 0
    double fxDirection[6] = {0, 1, 0, 0, 0, 0}; //前三个方向可调：X，Y，Z ；一次仅可控制一个方向
    double fcCtrlpara[7]={0, 0, 0, 0, 0, 0, 0}; //initial as 0
    double fcAdjLmt=5.0; // 5 厘米
    OnClearSet();
    OnSetForceCtrPara_A(fcType, fxDirection,fcCtrlpara,fcAdjLmt);
    OnSetSend();

	//设置力控指令
	double force=10;
 	OnClearSet();
    OnSetForceCmd_A(force);
    OnSetSend();
    //先设置力控参数后在目标点位再设置力控值

	//效果：在Y轴方向有个10N的力一直拽着手臂提起5厘米， 上下拖动手臂试试， 手臂像弹簧一样会回到原来的位置。力控阻抗下更柔顺


bool OnSetForceCtrPara_B(int fcType, double fxDir[6], double fcCtrlPara[7], double fcAdjLmt)
bool OnSetForceCmd_B(double force)




## （18）设置指定手臂的关节跟踪指令值
bool OnSetJointCmdPos_A(double joint[7])

bool OnSetJointCmdPos_B(double joint[7])

    joint指令角度  
    在位置跟随和扭矩模式下均有效


## （19）设置指定手臂的设置运行PVT指令
bool OnSetPVT_A(int id)

bool OnSetPVT_B(int id)

    id   运行指定id号的pvt路径
    需要在 OnSetTargetState_A（2）状态状态



## （20）设置指定手臂的拖动空间
bool OnSetDragSpace_A(int dgType);

bool OnSetDragSpace_B(int dgType);

    dgType取值如下
    0,       //退出拖动模式
    1,       //关节空间拖动
    2,       //笛卡尔空间X方向拖动
    3,       //笛卡尔空间Y方向拖动
    4,       //笛卡尔空间Z方向拖动
    5,       //笛卡尔空间旋转方向拖动
    注意： 
        1.关节拖动需要在关节阻抗状态下使用
        2.笛卡尔拖动需要在笛卡尔阻抗下使用
        3.切换不同拖动模式前需要退出拖动模式再切换，否则控制效果是叠加混乱的。

## （21）设置末端笛卡尔方向的旋转
### 自定义设置末端笛卡尔方向的旋转
    自定义设置左臂末端旋转方向fcType=1。 笛卡尔方向：CartCtrlPara前三个参数置为末端基于基座X Y Z顺序的旋转，后四个为保留参数，填0
    bool OnSetEefRot_A(int fcType, double CartCtrlPara[7]);
    
    自定义设置右臂臂末端旋转方向fcType=1。 笛卡尔方向：CartCtrlPara前三个参数置为末端基于基座X Y Z顺序的旋转，后四个为保留参数，填0
    bool OnSetEefRot_B(int fcType, double CartCtrlPara[7]);

### 实时末端笛卡尔方向的旋转
    设置左臂fcType=2，为系统自动计算末端笛卡尔旋转。 CartCtrlPara全填0
    bool OnSetEefRot_A(int fcType, double CartCtrlPara[7]);
    
    设置右臂fcType=2，为系统自动计算末端笛卡尔旋转。 CartCtrlPara全填0
    bool OnSetEefRot_B(int fcType, double CartCtrlPara[7]);

## （22）规划功能
### 关节空间PLN方式发送指令
    关节空间规划初始化
    bool OnInitPlnLmt(char * path);
    
    手臂关节规划
    bool OnSetPlnJoint_A(double start_joints[7], double stop_joints[7],double vel_ratio,double acc_ratio);
    bool OnSetPlnJoint_B(double start_joints[7], double stop_joints[7],double vel_ratio,double acc_ratio);
        path： 机器人配置参数文件*.MvKDCfg，请确认参数与使用机型是否对应
        start_joints： 起点各关节位置/当前点关节位置， 单位：度
        stop_joints： 目标点关节位置， 单位：度
        vel_ratio：规划器速度比例：范围0~1
        acc_ratio：规划器加速度比例：范围0~1

### 笛卡尔空间PLN方式发送指令
    创建点集
    void *FX_CPointSet_Create();

    销毁点集
    void FX_CPointSet_Destroy(void *pset);

    计算接口规划的点集下发给控制器以50HZ执行规   
    bool OnSetPlnCart_A(void *pset);
    bool OnSetPlnCart_B(void *pset);

    pset：由KinematicsSDK的规划接口得到的点集

    说明：点集规划频率应设为 50 Hz，由控制器整段执行。
    不建议在上位机逐点调用 OnSetJointCmdPos_A/B 替代本接口：
    逐点周期受上位机调度和通讯抖动影响，末端可能不平滑（详见 DEMO_C++/readme.md 规划示例提醒）。

### 中断规划运行，笛卡尔空间和关节空间都适用
	bool OnStopPlnJoint_A();
	bool OnStopPlnJoint_B();

## 协同运行，同时开始，只有路径长度速度相同，才会同时结束
    关节空间两个手臂同时规划运行，注意同时开始，不一定同时结束。
    bool CoRunPlnJoint(double start_joints_A[7], double stop_joints_A[7], double start_joints_B[7], double stop_joints_B[7], double vel_ratio, double acc_ratio);

    笛卡尔空间两个手臂从当前点规划方式运行到目标点，规划点位pset由KinematicsSDK的规划计算得出。
    bool CoRunPlnCart(void *pset0, void *pset1);
    
    同时中断两个手臂的规划运行，笛卡尔空间和关节空间都适用
    bool CoStopPln();

# 三、简明式接口介绍
    /////////////////////////////////////简明式接口Concise SDK API//////////////////////////////////////////////
	// 简明式接口，摒弃了老接口需要在OnClearSet() 和 OnSetSend()之间使用，且左右臂要的单独调取用，且需要查询伺服是否有错，清错后使用的逻辑。
	// 简明式接口自行在内部做错误状态检查。
	// 老接口和简明式接口并存兼容
	//使用简明式接口请注意：老接口中，以下接口未作变化，请正常使用：
				// //获取 设置 保存机器人配置参数
				// long OnSetIntPara(char paraName[30],long setValue);
				// long OnSetFloatPara(char paraName[30], double setValue);
				// long OnGetIntPara(char paraName[30],long * retValue);
				// long OnGetFloatPara(char paraName[30],double * retValue);
				// long OnSavePara();
				// ////////////////////////////////////////////////////////////////////////////////////////////////
				// //自动修正传感器偏移,测试中
				// long OnAutoRectifySensor();
				// ////////////////////////////////////////////////////////////////////////////////////////////////
				// //保存数据,该接口后要睡久一点,留够保存数据文件的时间,以防保存出错
				// bool OnSaveGatherData(char * path);
				// bool OnSaveGatherDataCSV(char* path);
				//  //释放机器人:只要有连接一定要释放,以便别的程序或者用户控制机器人
				// bool OnRelease();
				// //////////////////////////////////////////////////////////////////////
				// //获取SDK大版本号
				// long OnGetSDKVersion();
				// //升级控制器系统,本地升级包路径
				// bool OnUpdateSystem(char* local_path);
				// //下载控制器日志到本地
				// bool OnDownloadLog(char* local_path);
				// //本地文件上传到控制器远程目录， 绝对路径
				// bool OnSendFile(char* local_file, char* remote_file);
				// //控制器文件从远程传到本地目录， 绝对路径
				// bool OnRecvFile(char* local_file, char* remote_file);
				// ////////////////////////////////////////////////////////////////////////////////////////////////
				// //订阅数据接口,所有数据是结构体.
				// bool OnGetBuf(DCSS * ret);



## （1） 连接机器人
    // 连接机器人,log_switch（日志默认为关）： 0 关; 1 开。
    bool Connect(FX_UCHAR ip1, FX_UCHAR ip2, FX_UCHAR ip3, FX_UCHAR ip4, int log_switch=0);

## （2）日志开关
	//机器人日志开关, signal: 0 关; 1 开
	void LogSwitch(int signal);

## （3）软急停
	//指定手臂软急停, arm: "A" "B" "AB" 三种字符是许可值
	void EStop(const FX_CHAR* arm);

## （4）伺服软复位
	//指定关节伺服软复位, arm: "A" "B"  两种字符是许可值; axis:0~6
	void ServoReset(FX_CHAR arm, int axis);

## （5）清错
	//检查手臂错误并清错
	bool CheckArmError();
	//检查伺服错误并清错
	bool CheckServoError();
	//清除两手臂的错误
	void ClearErr();

## （6）设定工具
	//设置指定手臂的工具参数:运动学和动力学参数,运动学参数使正解到TCP, 动力学使扭矩模式可以正常使用
    //arm:"A" "B"  两种字符是许可值; kinePara:工具相对于末端法兰的位置的偏移（毫米）和姿态的旋转（角度，XYZ顺序）；dynPara：工具动力学参数，用提供的上位机软件可识别
	bool SetTool(FX_CHAR arm, double kinePara[6], double dynPara[10]);

## （7）切换为位置模式（刚度高）
	//设置指定手臂的速度和加速度和位置模式,注意PVT和拖动不受该速度限制。arm:"A" "B"  两种字符是许可值; velRatio:0~100; AccRatio:0~100
	bool SetJointMode(FX_CHAR arm, int velRatio, int AccRatio);

## （8）切换为关节阻抗模式
	//设置指定手臂的速度和加速度和关节阻抗模式。arm:"A" "B"  两种字符是许可值; velRatio:0~100; AccRatio:0~100; K:非负值； D：0~1
	bool SetImpJointMode(FX_CHAR arm, int velRatio, int AccRatio, double K[7], double D[7]);

## （9）切换为笛卡尔阻抗模式
	// 设置指定手臂的速度和加速度和笛卡尔阻抗模式。arm:"A" "B"  两种字符是许可值; velRatio:0~100; AccRatio:0~100; K:非负值； D：0~1
	// 如果不定义末端笛卡尔的旋转：RotType=0；double CartCtrlPara[7]={0}
	// 设置末端笛卡尔方向的旋转：
	// RotType=1，为自定义末端旋转方向； 笛卡尔方向：CartCtrlPara前三个参数置为末端基于基座X Y Z顺序的旋转，后四个为保留参数，填0；
	// RotType=2，为系统自动计算末端笛卡尔旋转； double CartCtrlPara[7]={0}
	bool SetImpCartMode(FX_CHAR arm, int velRatio, int AccRatio, double K[7], double D[7], int RotType, double CartCtrlPara[7]);

## （10）下发目标关节
	//设置指定手臂的关节空间位置指令（位置模式/关节阻抗/笛卡尔阻抗模式下均使用该指令下发目标位置）。  arm:"A" "B"  两种字符是许可值； joint：七个关节的目标角度(单位：度）
	bool SetJointPostionCmd(FX_CHAR arm, double joint[7]);

## （11）切换为力控模式
	//设置指定手臂的力控参数和力阻抗模式。arm:"A" "B"  两种字符是许可值; fxDir：任意定义方向； fcAdjLmt：力的调节范围，单位毫米
	bool SetImpForceMode(FX_CHAR arm, double fxDir[6],double fcAdjLmt);

## （12）下发力控指令
    //力控模式下下发力指令
	//设置指定手臂的力值：arm:"A" "B"  两种字符是许可值; force: 力，单位：牛
	bool SetForceCmd(FX_CHAR arm, double force);

## （13）规划运动到目标位置（位置模式下，规划执行频率50HZ）
	//关节空间规划初始化，只需初始化一次
	bool PlnInit(char * path);
	//关节空间下从当前点规划方式运行到目标点
	bool RunPlnJoint(FX_CHAR arm, double start_joints[7], double stop_joints[7],double vel_ratio,double acc_ratio);

	// 笛卡尔空间下从当前点规划方式运行到目标点，规划点位pset由KinematicsSDK计算接口FX_Robot_PLN_MOVLA计算得出。
	bool RunPlnCart(FX_CHAR arm, void* pset);

	//中断规划运行，笛卡尔空间和关节空间都适用
	bool StopPln(FX_CHAR arm);

## （14）PVT指令
	//上传本地PVT轨迹文件存为指定ID, arm:"A" "B"  两种字符是许可值; local_file:相对或绝对路径； serial:0~99
	bool SendPVT(FX_CHAR arm, char* local_file, long serial);
	//设置指定手臂的PVT号并立即运行该轨迹, arm:"A" "B"  两种字符是许可值； id：0~99(SendPVT上传的pvt文件的serial).特别注意运行PVT，需要将机器人位置调到PVT规划轨迹的起点
	bool RunPVT(FX_CHAR arm, int id);

## （15）拖动
	//拖动，每种拖动使用完毕需要退出拖动再切换为别的拖动模式，否则拖动效果是叠加混乱的哦。
	//设置指定手臂为关节拖动。 arm:"A" "B"  两种字符是许可值
	bool SetJointDrag(FX_CHAR arm);
	//设置指定手臂为笛卡尔拖动。 arm:"A" "B"  两种字符是许可值; type: "X" "Y" "Z" "R" 四种字符是许可值（X/Y/Z/旋转， 四个方向选一）;
	bool SetCartDrag(FX_CHAR arm, FX_CHAR type);
	//设置指定手臂退出拖动。arm:"A" "B"  两种字符是许可值
	bool ExitDrag(FX_CHAR arm);

## （16）末端工具通讯
	//手臂末端安装工具的通讯
	//清缓存数据。arm:"A" "B"  两种字符是许可值
	bool ClearChData(FX_CHAR arm);
	//获取指定手臂指定通道的数据. arm:"A" "B" 两种字符是许可值; ret_ch=1: CAN/CANFD  ret_ch=2: COM1  ret_ch=3: COM2
	long GetChData(FX_CHAR arm, unsigned char data_ptr[256], long* ret_ch);
	//给指定手臂指定通道发送数据. arm:"A" "B" 两种字符是许可值; ret_ch=1: CAN/CANFD  ret_ch=2: COM1  ret_ch=3: COM2
	long SetChData(FX_CHAR arm, unsigned char data_ptr[256], long size_int,long set_ch);

## （17）采集指令 
	//设置保存参数并开始采集数据
	bool StartCollectData(long targetNum, long targetID[35], long recordNum);
	//停止数据采集
	bool StopCollectData(); 
	//保存数据使用老接口：bool OnSaveGatherData(char * path);

## （18）下使能/复位
	//设置指定手臂下使能/复位。arm:"A" "B"  两种字符是许可值
	bool Disable(FX_CHAR arm);


# 四、扭矩模式下刚度和阻尼的建议：
    刚度用来衡量物体抗变形的能力。刚度越大，形变越小力的传导率高，运动时感觉很脆很硬；反之，刚度越小，形变大，形状恢复慢，传递力效率低，运动时感觉比较柔软富有韧性。
    阻尼用来衡量物体耗散振动能量的能力。阻尼越大，物体振幅减小越快，但对力、位移的响应迟缓，运动时感觉阻力大，有粘滞感； 阻尼越小，减震效果减弱，但运动阻力小，更流畅，停止到位置时有余震感。

    在精密定位、点无接触式操作的应用下，需要高刚度，中高阻尼的配合。高刚度确保消除擦产生大力，快速到达精确位置，足够的阻尼能够抑制震荡。
    在刚性表面打磨、装配应用下，需要低中刚度，高阻尼的配合。低刚度避免与环境强对抗导致不稳定和过大冲击力，高阻尼消耗能量，抑制接触震荡，稳定接触力。
    生物组织操作、海绵打磨等柔性环境接触应用下，需要中刚度中阻尼的配合。中等刚度提供一定的位置跟随能力同时避免压坏柔性物体，中度阻尼平衡响应速度和平稳性。
    在人机协作、示教编程等安全接触应用下，需要极低刚度和中度阻尼的配合。极低刚度使得机械臂非常的顺从，接触力很小也能感知，中等的阻尼提供基本稳定。

    # 协作机器人关节柔性显著，当使用纯关节阻抗时，需更低刚度避免震动，且希望机械臂有顺从性，因此采用低刚度配低阻尼。
    1-7关节刚度系数不超过2
    1-7关节阻尼系数0-1之间

    # 在笛卡尔阻抗模式下：
    1-3平移方向刚度系数不超过3000, 4-6旋转方向不超过100。 零空间刚度系数不超过20
    平移和旋转阻尼系数0-1之间




# 五、案例脚本
[SDK使用](DEMO_C++/readme.md)














