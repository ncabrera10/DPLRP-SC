package msh;

public class InsertionPotential implements Comparable<InsertionPotential>{

	public double cost;
	
	public String key;
	
	public InsertionPotential(double c, String k) {
		
		this.cost = c;
		this.key = k;
	}

	


	@Override
	public int compareTo(InsertionPotential o2) {
		return cost < o2.cost ? -1
		         : cost > o2.cost ? 1
		         : 0;
	}
	
	@Override
	public String toString() {
		return this.key+": "+this.cost;
	}
}
