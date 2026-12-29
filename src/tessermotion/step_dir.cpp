#include "tessermotion/step_dir.h"

#include <math.h>

#include "tessermotion/platform/lock.h"

namespace tessermotion {

namespace {

int signOf(int32_t v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

}  // namespace

void StepPlanner::configure(float acceleration, uint32_t tickHz, uint32_t minTicks) {
    tickHz_ = tickHz > 0 ? tickHz : 1;
    minTicks_ = minTicks > 0 ? minTicks : 1;
    if (!(acceleration > 0)) acceleration = 0;
    constexpr float kMaxAcceleration = 16777215.0f;
    if (acceleration > kMaxAcceleration) acceleration = kMaxAcceleration;
    accelerationQ8_ = static_cast<uint32_t>(acceleration * static_cast<float>(kSpeedScale) + 0.5f);
    if (acceleration > 0 && accelerationQ8_ == 0) accelerationQ8_ = 1;
    decelerationQ8_ = accelerationQ8_;
    maxSpeedQ8_ = 0;
    if (accelerationQ8_ == 0) {
        firstPeriodTicks_ = 1;
    } else {
        const float effectiveAcceleration = static_cast<float>(accelerationQ8_) / static_cast<float>(kSpeedScale);
        float period = sqrtf(2.0f / effectiveAcceleration);
        if (period > kMaxPeriodS) period = kMaxPeriodS;
        const float ticks = period * static_cast<float>(tickHz_);
        firstPeriodTicks_ =
            ticks >= 4294967295.0f ? UINT32_MAX : static_cast<uint32_t>(ticks + 0.5f);
    }
}

void StepPlanner::configureMove(float maxSpeed, float acceleration, float deceleration, uint32_t tickHz,
                                uint32_t minTicks) {
    configure(acceleration, tickHz, minTicks);
    if (!(deceleration > 0)) deceleration = 0;
    constexpr float kMaxAcceleration = 16777215.0f;
    if (deceleration > kMaxAcceleration) deceleration = kMaxAcceleration;
    decelerationQ8_ = static_cast<uint32_t>(deceleration * static_cast<float>(kSpeedScale) + 0.5f);
    if (deceleration > 0 && decelerationQ8_ == 0) decelerationQ8_ = 1;
    if (!(maxSpeed > 0)) maxSpeed = 0;
    if (maxSpeed > kMaxAcceleration) maxSpeed = kMaxAcceleration;
    maxSpeedQ8_ = static_cast<uint32_t>(maxSpeed * static_cast<float>(kSpeedScale) + 0.5f);
    if (maxSpeed > 0 && maxSpeedQ8_ == 0) maxSpeedQ8_ = 1;
    if (maxSpeedQ8_ > 0) {
        const uint64_t ticks =
            (static_cast<uint64_t>(tickHz_) * kSpeedScale + maxSpeedQ8_ - 1) / maxSpeedQ8_;
        if (ticks > firstPeriodTicks_) {
            firstPeriodTicks_ = ticks > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(ticks);
        }
    }
}

void StepPlanner::start(int dir) {
    speedQ8_ = 0;
    accelerationRemainder_ = 0;
    dir_ = dir > 0 ? 1 : -1;
}

uint32_t StepPlanner::next(int32_t target) {
    // The speed the train goes to: the target in its direction, else rest.
    const int64_t magnitude = target < 0 ? -static_cast<int64_t>(target) : static_cast<int64_t>(target);
    const uint64_t goal = signOf(target) == dir_ ? static_cast<uint64_t>(magnitude) * kSpeedScale : 0;
    if (speedQ8_ == 0 && goal == 0) return 0;
    return nextToward(goal, false);
}

uint32_t StepPlanner::nextMove(uint64_t stepsRemaining) {
    if (stepsRemaining == 0 || maxSpeedQ8_ == 0 || decelerationQ8_ == 0) return 0;
    const uint64_t distanceAfter = stepsRemaining - 1;
    const uint64_t maxSpeedSquared = static_cast<uint64_t>(maxSpeedQ8_) * maxSpeedQ8_;
    const uint64_t factor = static_cast<uint64_t>(decelerationQ8_) * kSpeedScale * 2;
    const uint64_t radicand = distanceAfter > maxSpeedSquared / factor ? maxSpeedSquared : distanceAfter * factor;
    const uint64_t goal = integerSqrt(radicand);
    const uint32_t period = nextToward(goal, true);
    if (stepsRemaining == 1) {
        speedQ8_ = 0;
        accelerationRemainder_ = 0;
    }
    return period;
}

uint32_t StepPlanner::nextStop() {
    if (speedQ8_ == 0 || decelerationQ8_ == 0) return 0;
    const uint64_t ticks = (static_cast<uint64_t>(tickHz_) * kSpeedScale + speedQ8_ / 2) / speedQ8_;
    uint32_t periodTicks = ticks > tickHz_ ? tickHz_ : static_cast<uint32_t>(ticks);
    if (periodTicks == 0) periodTicks = 1;
    const uint32_t out = periodTicks < minTicks_ ? minTicks_ : periodTicks;
    const uint64_t numerator = static_cast<uint64_t>(decelerationQ8_) * periodTicks + accelerationRemainder_;
    const uint64_t step = numerator / tickHz_;
    accelerationRemainder_ = numerator % tickHz_;
    speedQ8_ = step < speedQ8_ ? speedQ8_ - step : 0;
    return out;
}

uint32_t StepPlanner::nextToward(uint64_t goal, bool finiteMove) {
    if (speedQ8_ == 0 && accelerationQ8_ == 0) speedQ8_ = goal;
    if (speedQ8_ == 0 && goal == 0 && !finiteMove) return 0;

    // The period of this pulse: from the speed, or from rest, the first pulse
    // at a distance of one µstep under the acceleration (t = √(2/a)).
    uint32_t periodTicks = firstPeriodTicks_;
    if (speedQ8_ > 0) {
        const uint64_t ticks = (static_cast<uint64_t>(tickHz_) * kSpeedScale + speedQ8_ / 2) / speedQ8_;
        periodTicks = ticks > tickHz_ ? tickHz_ : static_cast<uint32_t>(ticks);
        if (periodTicks == 0) periodTicks = 1;
    }
    const uint32_t out = periodTicks < minTicks_ ? minTicks_ : periodTicks;

    // The speed after it: moved toward the goal by the acceleration over this
    // period, or jumped to it. A brake to rest keeps the train's direction
    // until it stops.
    if (accelerationQ8_ > 0 && speedQ8_ != goal) {
        const uint32_t acceleration = speedQ8_ < goal ? accelerationQ8_ : decelerationQ8_;
        const uint64_t numerator = static_cast<uint64_t>(acceleration) * periodTicks + accelerationRemainder_;
        const uint64_t step = numerator / tickHz_;
        accelerationRemainder_ = numerator % tickHz_;
        if (speedQ8_ < goal) {
            speedQ8_ = step < goal - speedQ8_ ? speedQ8_ + step : goal;
        } else if (speedQ8_ > goal) {
            speedQ8_ = step < speedQ8_ - goal ? speedQ8_ - step : goal;
        }
    } else if (accelerationQ8_ == 0) {
        speedQ8_ = goal;
    }
    return out;
}

uint64_t StepPlanner::integerSqrt(uint64_t value) {
    uint64_t result = 0;
    uint64_t bit = uint64_t(1) << 62;
    while (bit > value) bit >>= 2;
    while (bit != 0) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return result;
}

float StepPlanner::speed() const { return static_cast<float>(speedQ8_) / static_cast<float>(kSpeedScale); }

int32_t StepPlanner::roundedSpeed() const {
    const uint64_t rounded = (speedQ8_ + kSpeedScale / 2) / kSpeedScale;
    return rounded > static_cast<uint64_t>(INT32_MAX) ? INT32_MAX : static_cast<int32_t>(rounded);
}

StepProfile StepPlanner::profile() const {
    StepProfile p;
    p.accelerationQ8 = accelerationQ8_;
    p.decelerationQ8 = decelerationQ8_;
    p.maxSpeedQ8 = maxSpeedQ8_;
    p.firstPeriodTicks = firstPeriodTicks_;
    return p;
}

void StepPlanner::setProfile(const StepProfile& p) {
    accelerationQ8_ = p.accelerationQ8;
    decelerationQ8_ = p.decelerationQ8;
    maxSpeedQ8_ = p.maxSpeedQ8;
    firstPeriodTicks_ = p.firstPeriodTicks > 0 ? p.firstPeriodTicks : 1;
}

bool StepPlanner::canStopWithin(uint64_t steps) const {
    if (steps == 0) return false;
    if (speedQ8_ == 0 || decelerationQ8_ == 0) return true;
    // As nextMove(): the speed at a distance d before the end is √(2·dec·d).
    const uint64_t factor = static_cast<uint64_t>(decelerationQ8_) * kSpeedScale * 2;
    const uint64_t needed = (speedQ8_ * speedQ8_ + factor - 1) / factor;
    return steps - 1 >= needed;
}

namespace {

// Refill modes.
constexpr uint8_t kVelocity = 0;
constexpr uint8_t kMove = 1;
constexpr uint8_t kStop = 2;
constexpr uint8_t kTakeVelocity = 3;  // posted only: a velocity takes a move's train over

bool unitsFor(uint16_t microsteps, int64_t& units) {
    if (microsteps == 0 || microsteps > StepDirMotor::kPositionUnitsPerFullStep ||
        StepDirMotor::kPositionUnitsPerFullStep % microsteps != 0) {
        return false;
    }
    units = StepDirMotor::kPositionUnitsPerFullStep / microsteps;
    return true;
}

// Positions are bounded well inside int64, so differences of two never overflow.
constexpr int64_t kMaxPosition256 = int64_t(1) << 60;

}  // namespace

StepDirMotor::StepDirMotor(PulseOutput& output, TmcDriver& chip, StepDirGroup& group, const StepDirConfig& config,
                           Gpio* gpio)
    : output_(output),
      chip_(chip),
      group_(group),
      config_(config),
      gpio_(gpio ? gpio : &defaultGpio()) {}

void StepDirMotor::begin() {
    Guard g(lock());
    outputReady_.store(output_.begin(config_.step, config_.tickHz, config_.highTicks), std::memory_order_relaxed);
    gpio_->output(config_.dir, (dir_ > 0) != config_.invert);
    dirSet_ = false;
}

void StepDirMotor::update(uint64_t now) {
    Guard g(lock());
    settleTrain();
    if (group_.enabled() && !chip_.enabled()) {
        if (!lost_) lost();
        lost_ = true;
        return;
    }
    lost_ = false;
    if (moveActive_ && chip_.microsteps() != moveMicrosteps_) {
        // The pulses left were counted at the old resolution.
        if (train_) {
            output_.stop();
            dropTrain();
        }
        endMove(MoveState::Interrupted);
        planner_.rest();
        actual_.store(0, std::memory_order_relaxed);
        return;
    }
    // setVelocity() can sample the clock after Motion captured this tick's `now`.
    if (velocity_ != 0 && now >= renewedUs_ &&
        now - renewedUs_ > static_cast<uint64_t>(settings.deadmanMs) * 1000) {
        velocity_ = 0;
        target_.store(0, std::memory_order_relaxed);
    }
    // Limits and rates changed while something plays apply at once.
    const float limit = speedLimit();
    if (fabsf(velocity_) > limit) {
        velocity_ = velocity_ < 0 ? -limit : limit;
        target_.store(static_cast<int32_t>(lroundf(velocity_)), std::memory_order_relaxed);
    }
    if (moveActive_ && moveMaxSpeed_ > limit && limit >= 1) {
        moveMaxSpeed_ = static_cast<float>(lroundf(limit));
        postMove();
    }
    const float acceleration = ramp.acceleration > 0 ? ramp.acceleration : 0;  // NaN too
    if (train_ && !moveActive_ && acceleration != trainAcceleration_) {
        trainAcceleration_ = acceleration;
        StepPlanner scratch;
        scratch.configure(acceleration, config_.tickHz, config_.highTicks + 2);
        post(kVelocity, 0, scratch.profile());
    }
    if (!group_.enabled() || !outputReady_.load(std::memory_order_relaxed)) return;
    if (output_.running()) return;  // the train brakes to rest, or moves on, by itself
    settleTrain();                  // it may have drained since the top of this tick

    int64_t pulses = 0;
    int want;
    if (moveActive_) {
        pulses = pulsesToEnd();
        if (pulses == 0) {
            endMove(MoveState::Complete);
            return;
        }
        want = pulses > 0 ? 1 : -1;
    } else {
        want = signOf(target_.load(std::memory_order_relaxed));
        if (want == 0) return;
    }
    if (!dirSet_ || want != dir_) {
        // At rest: the direction changes now, and the first pulse waits for the
        // setup time, in a later tick.
        dir_ = want;
        gpio_->set(config_.dir, (dir_ > 0) != config_.invert);
        dirSet_ = true;
        dirSetUs_ = now;
        return;
    }
    if (now - dirSetUs_ < settings.dirSetupUs) return;

    // The refill's state, set while the output is stopped.
    if (moveActive_) {
        planner_.configureMove(moveMaxSpeed_, moveAcceleration_, moveDeceleration_, config_.tickHz,
                               config_.highTicks + 2);
        mode_ = kMove;
        moveStepsRemaining_ = static_cast<uint64_t>(pulses < 0 ? -pulses : pulses);
    } else {
        planner_.configure(acceleration, config_.tickHz, config_.highTicks + 2);
        trainAcceleration_ = acceleration;
        mode_ = kVelocity;
        moveStepsRemaining_ = 0;
    }
    planner_.start(dir_);
    trainGenerated_ = 0;
    seenSeq_ = mailboxSeq_.load(std::memory_order_relaxed);
    trainSteps_.store(0, std::memory_order_relaxed);
    if (!output_.start(*this)) {
        startFailures_.fetch_add(1, std::memory_order_relaxed);
        if (moveActive_) {
            endMove(MoveState::Failed);
            planner_.rest();
        }
        return;
    }
    train_ = true;
    trainDir_ = dir_;
    trainMicrosteps_ = chip_.microsteps();
    trainSteps64_ = 0;
}

void StepDirMotor::settleTrain() {
    if (!train_) return;
    // Read before draining the count: once the output has drained, the
    // refill is done with this train and the count is whole.
    const bool drained = !output_.running();
    trainSteps64_ += trainSteps_.exchange(0, std::memory_order_relaxed);
    if (chip_.microsteps() != trainMicrosteps_) commandedPositionValid_ = false;
    if (!drained) return;
    train_ = false;
    commitSteps(trainSteps64_, trainDir_, trainMicrosteps_);
    trainSteps64_ = 0;
    if (!moveActive_) return;
    if (pulsesToEnd() == 0) {
        endMove(MoveState::Complete);  // a hold that came too late to brake
    } else if (moveCancelled_) {
        endMove(MoveState::Cancelled);
    }
    // Else the train braked short of the end, or past it: the next goes on.
}

void StepDirMotor::dropTrain() {
    // After output_.stop(): the source isn't called again, so the count is
    // final, but the output dropped some of the pulses it holds.
    trainSteps64_ += trainSteps_.exchange(0, std::memory_order_relaxed);
    commitSteps(trainSteps64_, trainDir_, trainMicrosteps_);
    commandedPositionValid_ = false;
    train_ = false;
    trainSteps64_ = 0;
}

void StepDirMotor::commitSteps(uint64_t steps, int dir, uint16_t microsteps) {
    if (steps == 0) return;
    int64_t units = 0;
    if (!unitsFor(microsteps, units) || steps > static_cast<uint64_t>(kMaxPosition256 / units)) {
        commandedPositionValid_ = false;
        return;
    }
    const int64_t magnitude = static_cast<int64_t>(steps) * units;
    const int64_t next = commandedPosition256_ + (dir < 0 ? -magnitude : magnitude);
    if (next > kMaxPosition256 || next < -kMaxPosition256) {
        commandedPositionValid_ = false;
        return;
    }
    commandedPosition256_ = next;
}

int64_t StepDirMotor::livePosition() const {
    if (!train_) return commandedPosition256_;
    int64_t units = 0;
    if (!unitsFor(trainMicrosteps_, units)) return commandedPosition256_;
    const uint64_t steps = trainSteps64_ + trainSteps_.load(std::memory_order_relaxed);
    if (steps > static_cast<uint64_t>(kMaxPosition256 / units)) return commandedPosition256_;
    const int64_t magnitude = static_cast<int64_t>(steps) * units;
    return commandedPosition256_ + (trainDir_ < 0 ? -magnitude : magnitude);
}

int64_t StepDirMotor::pulsesToEnd() const {
    int64_t units = 0;
    if (!unitsFor(moveMicrosteps_, units)) return 0;
    return (moveEnd256_ - commandedPosition256_) / units;
}

void StepDirMotor::endMove(MoveState state) {
    moveActive_ = false;
    moveCancelled_ = false;
    moveState_ = state;
    velocity_ = 0;
    target_.store(0, std::memory_order_relaxed);
}

void StepDirMotor::post(uint8_t mode, uint32_t end, const StepProfile& profile) {
    // A sequence lock: odd while written. The refill skips a post it can't
    // read whole and takes it at its next call.
    const uint32_t seq = mailboxSeq_.load(std::memory_order_relaxed);
    mailboxSeq_.store(seq + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    mailboxMode_.store(mode, std::memory_order_relaxed);
    mailboxEnd_.store(end, std::memory_order_relaxed);
    mailboxAcceleration_.store(profile.accelerationQ8, std::memory_order_relaxed);
    mailboxDeceleration_.store(profile.decelerationQ8, std::memory_order_relaxed);
    mailboxMaxSpeed_.store(profile.maxSpeedQ8, std::memory_order_relaxed);
    mailboxFirstPeriod_.store(profile.firstPeriodTicks, std::memory_order_relaxed);
    mailboxSeq_.store(seq + 2, std::memory_order_release);
}

void StepDirMotor::takeMailbox() {
    const uint32_t seq = mailboxSeq_.load(std::memory_order_acquire);
    if (seq == seenSeq_ || (seq & 1u) != 0) return;
    const uint8_t mode = mailboxMode_.load(std::memory_order_relaxed);
    const uint32_t end = mailboxEnd_.load(std::memory_order_relaxed);
    StepProfile profile;
    profile.accelerationQ8 = mailboxAcceleration_.load(std::memory_order_relaxed);
    profile.decelerationQ8 = mailboxDeceleration_.load(std::memory_order_relaxed);
    profile.maxSpeedQ8 = mailboxMaxSpeed_.load(std::memory_order_relaxed);
    profile.firstPeriodTicks = mailboxFirstPeriod_.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acquire);
    if (mailboxSeq_.load(std::memory_order_relaxed) != seq) return;
    seenSeq_ = seq;
    // A new ramp for a velocity train: none once a move has taken it over.
    if (mode == kVelocity && mode_ != kVelocity) return;
    planner_.setProfile(profile);
    if (mode == kVelocity) return;
    if (mode == kTakeVelocity) {
        mode_ = kVelocity;  // from the move's speed, toward target_
        return;
    }
    if (mode != kMove) {
        mode_ = kStop;
        return;
    }
    // The end, in pulses from this train's start in its direction, modulo 2³².
    const uint32_t diff = end - trainGenerated_;
    const int64_t remaining = diff <= static_cast<uint32_t>(INT32_MAX)
                                  ? static_cast<int64_t>(diff)
                                  : static_cast<int64_t>(diff) - (int64_t(1) << 32);
    if (remaining > 0 && planner_.canStopWithin(static_cast<uint64_t>(remaining))) {
        mode_ = kMove;
        moveStepsRemaining_ = static_cast<uint64_t>(remaining);
    } else {
        // Too close, or behind: brake; the next train comes back.
        mode_ = kStop;
    }
}

void StepDirMotor::rest() {
    Guard g(lock());
    // A train that has already drained ends as it would at the next tick; one
    // still playing loses the pulses queued past the count: the position goes.
    settleTrain();
    const bool playing = train_;
    output_.stop();
    if (playing) dropTrain();
    if (moveActive_) endMove(MoveState::Interrupted);
    planner_.rest();
    velocity_ = 0;
    target_.store(0, std::memory_order_relaxed);
    actual_.store(0, std::memory_order_relaxed);
}

void StepDirMotor::lost() {
    rest();
    commandedPositionValid_ = false;  // the shaft was free
}

void StepDirMotor::enable(bool on) {
    Guard g(lock());
    if (on && group_.enabled()) {
        chip_.enable(true);  // off by itself, the group still on
        lost_ = false;
        return;
    }
    group_.enable(on);
}

bool StepDirMotor::enabled() {
    Guard g(lock());
    return group_.enabled() && chip_.enabled();
}

bool StepDirMotor::setVelocity(float microstepsPerSecond) {
    Guard g(lock());
    settleTrain();
    if (!enabled() || !chip_.present()) return false;
    if (!isfinite(microstepsPerSecond)) microstepsPerSecond = 0;
    const float limit = speedLimit();
    if (microstepsPerSecond > limit) microstepsPerSecond = limit;
    if (microstepsPerSecond < -limit) microstepsPerSecond = -limit;
    if (moveActive_) {
        // The velocity takes over from the move's speed, without stopping;
        // the pulses so far still count.
        endMove(MoveState::Cancelled);
        if (train_) {
            const float acceleration = ramp.acceleration > 0 ? ramp.acceleration : 0;
            StepPlanner scratch;
            scratch.configure(acceleration, config_.tickHz, config_.highTicks + 2);
            trainAcceleration_ = acceleration;
            post(kTakeVelocity, 0, scratch.profile());
        }
    }
    velocity_ = microstepsPerSecond;
    target_.store(static_cast<int32_t>(lroundf(microstepsPerSecond)), std::memory_order_relaxed);
    renewedUs_ = nowUs();
    return true;
}

bool StepDirMotor::moveGuards(bool force, float& maxSpeed, float acceleration, float deceleration,
                              int64_t& units) {
    if (!enabled() || !chip_.present() || !outputReady_.load(std::memory_order_relaxed)) return false;
    if (!commandedPositionValid_ && !force) return false;
    if (velocity_ != 0 && !force) return false;
    if (!ratesOk(maxSpeed, acceleration, deceleration)) return false;

    const uint16_t microsteps = chip_.microsteps();
    if (!unitsFor(microsteps, units)) return false;
    // A move or a train counted at another resolution can't be extended.
    if (moveActive_ && moveMicrosteps_ != microsteps) return false;
    if (train_ && trainMicrosteps_ != microsteps) return false;
    return true;
}

float StepDirMotor::speedLimit() const {
    const float limit = settings.maxSpeed > 0 && isfinite(settings.maxSpeed) ? settings.maxSpeed : 0;
    return limit < 51200.0f ? limit : 51200.0f;
}

bool StepDirMotor::ratesOk(float& maxSpeed, float acceleration, float deceleration) const {
    if (!isfinite(maxSpeed) || !isfinite(acceleration) || !isfinite(deceleration) || maxSpeed <= 0 ||
        acceleration <= 0 || deceleration <= 0 || acceleration > 4000000.0f || deceleration > 4000000.0f) {
        return false;
    }
    const float limit = speedLimit();
    if (limit <= 0) return false;
    if (maxSpeed > limit) maxSpeed = limit;
    const long rounded = lroundf(maxSpeed);
    if (rounded < 1) return false;
    maxSpeed = static_cast<float>(rounded);
    return true;
}

void StepDirMotor::postMove() {
    if (!train_ || !moveActive_) return;
    StepPlanner scratch;
    scratch.configureMove(moveMaxSpeed_, moveAcceleration_, moveDeceleration_, config_.tickHz,
                          config_.highTicks + 2);
    if (moveCancelled_) {
        post(kStop, 0, scratch.profile());
        return;
    }
    // The refill goes on to the end, or brakes and the next train comes back.
    const int64_t pulses = pulsesToEnd();
    const int64_t along = trainDir_ < 0 ? -pulses : pulses;
    post(kMove, static_cast<uint32_t>(along), scratch.profile());
}

bool StepDirMotor::startMove(int64_t end256, int64_t units, float maxSpeed, float acceleration,
                             float deceleration) {
    if (end256 > kMaxPosition256 || end256 < -kMaxPosition256) return false;
    // From where the position counts: the playing train's start, or rest.
    const int64_t pulses = (end256 - commandedPosition256_) / units;
    if (pulses > INT32_MAX || pulses < -static_cast<int64_t>(INT32_MAX)) return false;

    moveEnd256_ = end256;
    moveMaxSpeed_ = maxSpeed;
    moveAcceleration_ = acceleration;
    moveDeceleration_ = deceleration;
    moveMicrosteps_ = static_cast<uint16_t>(kPositionUnitsPerFullStep / units);
    moveCancelled_ = false;
    if (!train_ && pulses == 0) {
        endMove(MoveState::Complete);
        return true;
    }
    moveActive_ = true;
    moveState_ = MoveState::Running;
    postMove();  // retargets a playing train
    // A velocity this replaces: the refill reads the post first.
    velocity_ = 0;
    target_.store(0, std::memory_order_relaxed);
    return true;
}

bool StepDirMotor::moveRelative(int32_t steps, float maxSpeed, float acceleration, float deceleration, bool force) {
    Guard g(lock());
    settleTrain();
    int64_t units = 0;
    if (!moveGuards(force, maxSpeed, acceleration, deceleration, units)) return false;
    // Running moves add up; else from here (a playing train's pulses so far).
    const int64_t base = moveActive_ ? moveEnd256_ : livePosition();
    return startMove(base + static_cast<int64_t>(steps) * units, units, maxSpeed, acceleration, deceleration);
}

bool StepDirMotor::moveTo(int64_t position256, float maxSpeed, float acceleration, float deceleration, bool force) {
    Guard g(lock());
    settleTrain();
    int64_t units = 0;
    if (!moveGuards(force, maxSpeed, acceleration, deceleration, units)) return false;
    if (position256 > kMaxPosition256 || position256 < -kMaxPosition256) return false;
    // The nearest pulse, on the grid the count is on.
    const int64_t base = livePosition();
    const int64_t d = position256 - base;
    const int64_t pulses = (d >= 0 ? d + units / 2 : d - units / 2) / units;
    return startMove(base + pulses * units, units, maxSpeed, acceleration, deceleration);
}

bool StepDirMotor::setMoveRates(float maxSpeed, float acceleration, float deceleration) {
    Guard g(lock());
    settleTrain();
    if (!moveActive_ || !ratesOk(maxSpeed, acceleration, deceleration)) return false;
    moveMaxSpeed_ = maxSpeed;
    moveAcceleration_ = acceleration;
    moveDeceleration_ = deceleration;
    postMove();  // a train between trains takes them when it starts
    return true;
}

StepDirMotor::MoveRates StepDirMotor::moveRates() {
    Guard g(lock());
    settleTrain();
    if (!moveActive_) return MoveRates{};
    return MoveRates{moveMaxSpeed_, moveAcceleration_, moveDeceleration_};
}

float StepDirMotor::velocity() {
    Guard g(lock());
    return velocity_;
}

float StepDirMotor::actualVelocity() { return static_cast<float>(actual_.load(std::memory_order_relaxed)); }

int64_t StepDirMotor::commandedPosition256() {
    Guard g(lock());
    settleTrain();
    return commandedPosition256_;
}

int64_t StepDirMotor::livePosition256() {
    Guard g(lock());
    settleTrain();
    return livePosition();
}

bool StepDirMotor::commandedPositionValid() {
    Guard g(lock());
    settleTrain();
    return commandedPositionValid_;
}

bool StepDirMotor::zeroCommandedPosition() {
    Guard g(lock());
    settleTrain();
    if (!enabled() || moveActive_ || velocity_ != 0 || train_ ||
        target_.load(std::memory_order_relaxed) != 0 || actual_.load(std::memory_order_relaxed) != 0 ||
        output_.running()) {
        return false;
    }
    commandedPosition256_ = 0;
    commandedPositionValid_ = true;
    return true;
}

bool StepDirMotor::setCommandedPosition(int64_t position256) {
    Guard g(lock());
    settleTrain();
    if (position256 > kMaxPosition256 || position256 < -kMaxPosition256) return false;
    const int64_t shift = position256 - livePosition();
    const int64_t base = commandedPosition256_ + shift;
    if (base > kMaxPosition256 || base < -kMaxPosition256) return false;
    if (moveActive_) {
        const int64_t end = moveEnd256_ + shift;
        if (end > kMaxPosition256 || end < -kMaxPosition256) return false;
        moveEnd256_ = end;  // the move keeps its remaining distance
    }
    commandedPosition256_ = base;
    commandedPositionValid_ = true;
    return true;
}

StepDirMotor::MoveState StepDirMotor::moveState() {
    Guard g(lock());
    settleTrain();
    return moveState_;
}

void StepDirMotor::hold() {
    Guard g(lock());
    settleTrain();
    if (moveActive_) {
        if (train_) {
            moveCancelled_ = true;
            moveState_ = MoveState::Stopping;
            postMove();
        } else {
            endMove(MoveState::Cancelled);
        }
        return;
    }
    velocity_ = 0;
    target_.store(0, std::memory_order_relaxed);
}

uint16_t StepDirMotor::microsteps() { return chip_.microsteps(); }

void StepDirMotor::claim(const char* owner) {
    Guard g(lock());
    owner_ = owner ? owner : "";
}

void StepDirMotor::release() {
    Guard g(lock());
    owner_.clear();
}

std::string StepDirMotor::owner() {
    Guard g(lock());
    return owner_;
}

bool StepDirMotor::present() { return chip_.present(); }

void StepDirMotor::stop() { group_.enable(false); }

size_t StepDirMotor::nextPeriods(uint32_t* ticks, size_t max) {
    takeMailbox();
    size_t n = 0;
    if (mode_ == kMove) {
        while (n < max && moveStepsRemaining_ > 0) {
            const uint32_t period = planner_.nextMove(moveStepsRemaining_);
            if (period == 0) break;
            ticks[n++] = period;
            --moveStepsRemaining_;
        }
    } else if (mode_ == kStop) {
        while (n < max) {
            const uint32_t period = planner_.nextStop();
            if (period == 0) break;
            ticks[n++] = period;
        }
    } else {
        const int32_t target = target_.load(std::memory_order_relaxed);
        while (n < max) {
            const uint32_t period = planner_.next(target);
            if (period == 0) break;
            ticks[n++] = period;
        }
    }
    if (n > 0) {
        trainGenerated_ += static_cast<uint32_t>(n);
        trainSteps_.fetch_add(static_cast<uint32_t>(n), std::memory_order_relaxed);
    }
    const int32_t speed = planner_.roundedSpeed() * planner_.dir();
    actual_.store(speed, std::memory_order_relaxed);
    return n;
}

StepDirGroup::StepDirGroup(int enable, Gpio* gpio) : enable_(enable), gpio_(gpio ? gpio : &defaultGpio()) {}

bool StepDirGroup::add(StepDirMotor& motor) {
    if (count_ >= kMaxMotors) return false;
    motors_[count_++] = &motor;
    return true;
}

void StepDirGroup::begin() {
    Guard g(lock());
    if (enable_ >= 0) gpio_->output(enable_, !enabled_);  // disabled: high
}

void StepDirGroup::enable(bool on) {
    Guard g(lock());
    if (on == enabled_) return;
    enabled_ = on;
    if (enable_ >= 0) gpio_->set(enable_, !on);
    for (size_t i = 0; i < count_; i++) {
        if (!on) motors_[i]->rest();
        motors_[i]->chip_.enable(on);
    }
}

bool StepDirGroup::enabled() {
    Guard g(lock());
    return enabled_;
}

void StepDirGroup::stop() { enable(false); }

}  // namespace tessermotion
