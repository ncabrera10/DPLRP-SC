package simulation;

import parameters.GlobalParametersReader;

/**
 * Hand tests of the time used by future requests in {@link MultiKnapsackApproximation}. The day has 420 minutes.
 */
public class MultiKnapsackTest {

	private static final double NOT_POSSIBLE = Double.POSITIVE_INFINITY;
	private static int failures = 0;
	private static int checks = 0;

	public static void main(String[] args) {
		GlobalParametersReader.initialize(args[0]);
		check("route ends at 200, now 100", 220, MultiKnapsackApproximation.computeTimeLeft(200, 100));
		check("back since 200, now 300", 120, MultiKnapsackApproximation.computeTimeLeft(200, 300));
		check("back at 200, request at 300", 60, MultiKnapsackApproximation.computeNewTripCost(60, 300));
		check("idle worker, request at 300", 60, MultiKnapsackApproximation.computeNewTripCost(60, 300));
		check("trip ends at 420", 60, MultiKnapsackApproximation.computeNewTripCost(60, 360));
		check("trip ends at 421", NOT_POSSIBLE, MultiKnapsackApproximation.computeNewTripCost(60, 361));
		check("idle worker, trip ends at 421", NOT_POSSIBLE, MultiKnapsackApproximation.computeNewTripCost(60, 361));
		check("direct trip ends at 420", 1, Simulator.directTripFits(360, 25, 20, 15) ? 1:0);
		check("direct trip ends at 421", 0, Simulator.directTripFits(361, 25, 20, 15) ? 1:0);
		System.out.println((checks-failures)+" of "+checks+" checks passed");
		System.exit(failures == 0 ? 0 : 1);
	}

	private static void check(String name, double expected, double actual) {
		checks++;
		if(expected != actual) {
			failures++;
			System.out.println("FAILED "+name+": expected "+expected+", got "+actual);
		}
	}
}
