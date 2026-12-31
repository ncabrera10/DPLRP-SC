package core;

import java.util.Random;

/**
 * Implements a insertion heuristic. The heuristic tries to insert a request into a route
 *
 */
public class InsertionSamplingHeuristic implements Algorithm, RandomizedHeuristic{
	/**
	 * The split procedure
	 */
	private final Insertor s;
	
	/**
	 * The route
	 */
	
	private final Route r;

	public InsertionSamplingHeuristic(final Route r,final Insertor s){
		this.s=s;
		this.r=r;
	}

	@Override
	public Solution run() {
		return s.insert(this.r);
	}

	@Override
	public void setRandomized(boolean flag) {
		// TODO Auto-generated method stub
		
	}

	@Override
	public void setRandomGen(Random rnd) {
		// TODO Auto-generated method stub
		
	}

	@Override
	public boolean isRandomized() {
		// TODO Auto-generated method stub
		return false;
	}

	@Override
	public void setRandomizationFactor(int K) {
		// TODO Auto-generated method stub
		
	}

	

}
