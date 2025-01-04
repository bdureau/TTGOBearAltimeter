/****************************************************************
* title: Alti case
* author: Boris du Reau
* version: 1.0
* date: 28/03/2024
* 
* Description: 
* Howto use it:
* Modify the variables values so that it fits to your rocket tube 
* then just click on "compile and render" 
* Note that all units ar metrics
*****************************************************************/

/* adjust variables here */ 

/* Do not modify anything after that unless you know what you are doing*/

module roundedcube(xdim, ydim, zdim,rdim) {
    hull(){
        translate([rdim, rdim,0]) cylinder(r=rdim, h=zdim);
        translate([xdim-rdim, rdim,0]) cylinder(r=rdim, h=zdim);
        translate([rdim, ydim -rdim,0]) cylinder(r=rdim, h=zdim);
        translate([xdim-rdim, ydim-rdim,0]) cylinder(r=rdim, h=zdim);
    }
}


module box() {
difference() {
    union() {
        difference() {
            union() {
                translate([0,0,-2])roundedcube(27 +(2*1.6), 57+ (2*1.6), 20,3); 
                difference() {
                    #translate ([(27 +(2*1.6))/2,57+ (2*1.6),12]) #cylinder(r=27/2, h=6, $fn=100);
                    #translate ([(27 +(2*1.6))/2,57+ (2*1.6),12]) #cylinder(r=16/2, h=6, $fn=100);
                }
            } 
            #translate ([1.6,1.6,-2]) roundedcube(27, 57, 18,2);
            
        }     
        #translate([0+2,2,8])cylinder(r=2, h=20, center = true, $fn =100);
        #translate([0+28,2,8])cylinder(r=2, h=20, center = true, $fn =100);
        #translate([0+2,58,8])cylinder(r=2, h=20, center = true, $fn =100);
        #translate([0+28,58,8])cylinder(r=2, h=20, center = true, $fn =100);
        
        
    }
    

    #translate([0+2,2,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    #translate([0+28,2,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    #translate([0+2,58,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    #translate([0+28,58,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    
    
    #translate([(27 +(2*1.6))/2,1,0])cube([10,2,4], center = true);
    
}
    
}

module cover() {
difference() {
    union() {
        difference() {
            translate([0,0,0])roundedcube(27 +(2*1.6), 57+ (2*1.6), 2,3); 
            //#translate ([1.6,1.6,0]) roundedcube(27, 57, 2,2);    
        }
        #translate([0+2,2,1])cylinder(r=2, h=2, center = true, $fn =100);
        #translate([0+28,2,1])cylinder(r=2, h=2, center = true, $fn =100);
        #translate([0+2,58,1])cylinder(r=2, h=2, center = true, $fn =100);
        #translate([0+28,58,1])cylinder(r=2, h=2, center = true, $fn =100);
    }
    #translate([0+2,2,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    #translate([0+28,2,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    #translate([0+2,58,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    #translate([0+28,58,0])cylinder(r=2/2, h=30, center = true, $fn =100);
    
    
    #translate([(27 +(2*1.6))/2,19+(31/2),2]) cube([18, 28, 4], center = true);
    #translate([(27 +(2*1.6))/2,19+(31/2),0])resize([22,32])rotate([0,0,45])cylinder(h=2, r1= 20, r2 = 32, $fn=4);
    
    #translate([5,5,0]) cube([4,5.5,4]);
    #translate([(27 +(2*1.6))-9,5,0]) 
    cube([4,5.5,4]);
} 
    
}

//box();
cover();
