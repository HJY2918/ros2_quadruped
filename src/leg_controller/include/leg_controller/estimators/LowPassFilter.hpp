#ifndef LOWPASSFILTER_HPP_
#define LOWPASSFILTER_HPP_


class LowPassFilter {
public:
    LowPassFilter(double samplePeriod, double cutFrequency);

    // 析构函数，默认实现
    ~LowPassFilter() = default;

    void addValue(double newValue);

    // [[nodiscard]] 是编译器的提醒机制，作用是警告调用者不要忽略返回值
    [[nodiscard]] double getValue() const;

    void clear();

private:
    double weight_;
    double pass_value_{};
    bool start_;
};


#endif //LOWPASSFILTER_H
