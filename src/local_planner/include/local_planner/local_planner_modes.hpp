#ifndef LOCAL_PLANNER_MODES_HPP
#define LOCAL_PLANNER_MODES_HPP

/*!
  Enum for control modes
   */
enum class LocalPlannerMode 
{
  STAND,   // 站立模式
  STEP     // 步态模式
  // INVALID, // 无效模式
};

enum class LegPlanMode
{
  CONNECT_STANCE, // 连接支撑
  LEAP_STANCE,    // 跳跃支撑
  FLIGHT,         // 飞行
  LAND_STANCE     // 着陆支撑
};


#endif  // LOCAL_PLANNER_MODES_HPP