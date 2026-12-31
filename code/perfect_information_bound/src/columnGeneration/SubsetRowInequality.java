package columnGeneration;

import java.util.ArrayList;

import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractCutGenerator;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

/**
 * Class represent a subset row inequality as proposed by Jepsen.
 * @author nicolas.cabrera-malik
 *
 */
public class SubsetRowInequality extends AbstractInequality implements Comparable<SubsetRowInequality>{
	
	/** Vertices in the cut set **/
	public final ArrayList<Integer> cutSet;
	
	/**
	 * Routes that are included in the inequality
	 */
	public ArrayList<RoutePattern> routes;
	
	/**
	 * Coefficients associated to each route in the inequality
	 */
	public ArrayList<Integer> coefficients;
	
	/**
	 * IDs of the routes that are included in the inequality
	 */
	public ArrayList<Integer> routes_ids;
	
	/**
	 * Id of the inequality
	 */
	public final int id;
	
	/**
	 * Violation (at the moment of creation)
	 */
	public final double violation;
	
	/**
	 * This method creates a new subset row inequality
	 * @param maintainingGenerator
	 * @param cutSet subset of nodes
	 * @param routes list of route patterns
	 * @param coefficients coefficients associated to each route 
	 * @param id id of the inequality
	 * @param viol violation of the constraint
	 * @param routes_id ids of the routes in the current inequality
	 */
	public SubsetRowInequality(AbstractCutGenerator<CG,CGMasterData> maintainingGenerator, ArrayList<Integer> cutSet,ArrayList<RoutePattern> routes,ArrayList<Integer>coefficients,int id,double viol,ArrayList<Integer>routes_id) {
		super(maintainingGenerator);
		this.cutSet=cutSet;
		this.routes=routes;
		this.routes_ids=routes_id;
		this.coefficients=coefficients;
		this.id=id;
		this.violation=viol;
	}

	@Override
	public boolean equals(Object o) {
		if(this==o)
			return true;
		else if(!(o instanceof SubsetRowInequality))
			return false;
		SubsetRowInequality other=(SubsetRowInequality)o;
		return this.cutSet.equals(other.cutSet);
	}

	@Override
	public int hashCode() {
		return cutSet.hashCode();
	}

	@Override
	public String toString() {
	
		String cut = "";
		for(int i=0;i<routes.size();i++) {
			cut += Math.floor(coefficients.get(i)/2)+"*X_"+routes.get(i).id+" +";
		}
		cut += "<= 1 | S={";
		for(int i=0;i<cutSet.size();i++) {
			cut += cutSet.get(i)+" , ";
		}
		cut += " }" + " with a violation of: "+violation;
		return "The cut: "+id+" - "+cut;
	}

	@Override
	public int compareTo(SubsetRowInequality o) {
		if(violation > o.violation) {
			return(-1);
		}
		return violation == o.violation?0:1;
	}

	public boolean containsRoute(int route_id) {
		for (final int i : routes_ids) {
	        if (i == route_id) {
	            return true;
	        }
	    }
	    return false;
	}
}
