#ifndef FOLLOWER_REFERENCE_FOLLOW_SIGN_H
#define FOLLOWER_REFERENCE_FOLLOW_SIGN_H

/* Main-arm joint target -> follower joint target sign for reference follow.
 * J0 is physically mirrored relative to the main arm. Keep the calibrated
 * feedback/local-gravity direction unchanged and flip only the follow target. */
static const float reference_follow_sign[6] = {-1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};

#endif
